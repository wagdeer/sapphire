#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sapphire/common/config.hpp>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {

[[noreturn]] void fail(const std::string& message) {
  std::cerr << "FAILED: " << message << '\n';
  std::exit(EXIT_FAILURE);
}

void expect(bool condition, const std::string& message) {
  if (!condition) {
    fail(message);
  }
}

void expectNear(double actual, double expected, const std::string& message) {
  if (std::abs(actual - expected) > 1e-12) {
    fail(message);
  }
}

std::string activeToml(const std::filesystem::path& path) {
  std::ifstream input(path);
  if (!input) {
    fail("unable to read " + path.string());
  }
  std::ostringstream active;
  std::string line;
  while (std::getline(input, line)) {
    bool in_string = false;
    size_t end = line.size();
    for (size_t i = 0; i < line.size(); ++i) {
      if (line[i] == '"') {
        in_string = !in_string;
      }
      if (!in_string && line[i] == '#') {
        end = i;
        break;
      }
    }
    active << line.substr(0, end) << '\n';
  }
  return active.str();
}

void expectCallerDefaults(const sapphire::Config& config, const std::string& profile) {
  expect(config.methodB.map_directory.empty(), profile + ": caller override starts empty");
  expect(!config.methodB.enabled, profile + ": methodB.enabled is not a switch");
}

std::filesystem::path writeConfig(const std::string& filename, const std::string& contents) {
  const std::filesystem::path path = std::filesystem::temp_directory_path() / filename;
  std::ofstream stream(path);
  if (!stream) {
    fail("unable to create temporary config");
  }
  stream << contents;
  return path;
}

std::string validConfig(double gravity, const std::string& quaternion) {
  return "[imu]\n"
         "gravity = " +
         std::to_string(gravity) +
         "\n"
         "[imu.noise]\n"
         "accel_noise_density = 0.000196\n"
         "gyro_noise_density = 0.000152\n"
         "accel_random_walk = 0.000165\n"
         "gyro_random_walk = 0.0000655\n"
         "[extrinsics.T_imu_lidar]\n"
         "translation = [0.1, -0.2, 0.3]\n"
         "rotation_xyzw = " +
         quaternion + "\n";
}

void testProjectConfig() {
  const auto config = sapphire::loadConfig(std::filesystem::path(SAPPHIRE_SOURCE_DIR) / "cfg" / "mid360.toml");

  expectNear(config.imu.init.gravity_mag, 9.80665, "gravity value");
  expectNear(config.odometry.voxel_size, 0.25, "deskewed-scan voxel size");
  expectNear(config.odometry.crop_box.min_x, -0.5, "crop box minimum X");
  expectNear(config.methodB.max_range_m, 0.0, "methodB max_range_m default");
  expectNear(config.methodB.map_range_m, 30.0, "methodB map_range_m default");
  expect(config.methodB.voxel_capacity == 350000, "methodB voxel_capacity default");
  expect(!config.methodB.local_feedback, "methodB local_feedback default");
  expect(config.methodB.local_feedback_ba, "methodB local_feedback_ba default");
  expect(!config.methodB.gravity_aligned_output, "methodB gravity_aligned_output default");
  expect(!config.methodB.enabled, "methodB.enabled is not read");
  expect(config.methodB.map_directory.empty(), "caller override starts empty");
  expect(config.pgo.enabled, "module profile enables the mapping backend");
  expectNear(config.pgo.map_voxel_size, 0.8, "PGO sparse-map voxel size");
  expect(config.sensor.lidar.time_field == "auto", "Mid-360 profile leaves time_field automatic");
  expect(config.sensor.lidar.time_unit == "auto", "Mid-360 profile leaves time_unit automatic");
  expect(config.sensor.lidar.time_ref == "auto", "Mid-360 profile leaves time_ref automatic");
  expectNear(config.sensor.lidar.max_scan_duration, 0.5, "Mid-360 profile uses the 0.5 s scan window");
  expect(config.extrinsics.T_imu_lidar.matrix().isApprox(Eigen::Matrix4d::Identity(), 1e-12), "referenced DLIO extrinsic must be identity");
}

void testQuaternionNormalization() {
  const auto path = writeConfig("sapphire_config_normalization.toml", validConfig(9.80665, "[0.0, 0.0, 0.0, 2.0]"));
  const auto config = sapphire::loadConfig(path);
  std::filesystem::remove(path);

  expect(config.extrinsics.T_imu_lidar.rotation().isApprox(Eigen::Matrix3d::Identity(), 1e-12), "non-unit quaternion must be normalized");
  expect(config.extrinsics.T_imu_lidar.translation().isApprox(Eigen::Vector3d(0.1, -0.2, 0.3), 1e-12), "translation must be parsed");
}

void testInvalidGravityRejected() {
  const auto path = writeConfig("sapphire_config_bad_gravity.toml", validConfig(-9.80665, "[0.0, 0.0, 0.0, 1.0]"));
  bool threw = false;
  try {
    (void)sapphire::loadConfig(path);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  std::filesystem::remove(path);
  expect(threw, "negative gravity must be rejected");
}

void testSensorLidarDefaultsWithoutSection() {
  const auto path = writeConfig("sapphire_config_no_sensor_lidar.toml", validConfig(9.80665, "[0.0, 0.0, 0.0, 1.0]"));
  const auto config = sapphire::loadConfig(path);
  std::filesystem::remove(path);

  expect(config.sensor.lidar.time_field == "auto", "missing sensor.lidar keeps time_field auto");
  expect(config.sensor.lidar.time_unit == "auto", "missing sensor.lidar keeps time_unit auto");
  expect(config.sensor.lidar.time_ref == "auto", "missing sensor.lidar keeps time_ref auto");
  expectNear(config.sensor.lidar.max_scan_duration, 0.5, "missing sensor.lidar keeps max_scan_duration at 0.5");
  expectNear(config.sensor.lidar.header_tolerance, 0.5, "missing sensor.lidar keeps header_tolerance at 0.5");
  expect(config.output.trajectory_dir.empty(), "missing output keeps the TUM dump disabled");
  expect(config.output.trajectory_file == "trajectory.tum", "missing output keeps the default TUM file name");
  expect(sapphire::trajectoryOutputPath(config).empty(), "disabled dump has no output path");
}

void testLegacyAccelUnitIgnored() {
  const auto path = writeConfig("sapphire_config_accel_unit.toml", validConfig(9.80665, "[0.0, 0.0, 0.0, 1.0]") +
                                                                     "[sensor.imu]\naccel_unit = \"meters\"\n"
                                                                     "[odometry.eskf]\nsigma_rotation = 0.02\n"
                                                                     "chart = \"gal3_right\"\n");
  const auto config = sapphire::loadConfig(path);
  std::filesystem::remove(path);
  expectNear(config.imu.init.gravity_mag, 9.80665, "legacy ESKF and accel_unit keys do not block loading");
}

void testTrajectoryOutputPath() {
  const auto path = writeConfig("sapphire_config_trajectory_output.toml", validConfig(9.80665, "[0.0, 0.0, 0.0, 1.0]") +
                                                                              "[output]\n"
                                                                              "trajectory_dir = \"/tmp/estimates\"\n"
                                                                              "trajectory_file = \"sapphire/S3E_Dormitory_1/alpha.tum\"\n");
  const auto config = sapphire::loadConfig(path);
  std::filesystem::remove(path);
  expect(config.output.trajectory_dir == "/tmp/estimates", "output.trajectory_dir must be parsed");
  expect(config.output.trajectory_file == "sapphire/S3E_Dormitory_1/alpha.tum", "output.trajectory_file must be parsed");
  expect(sapphire::trajectoryOutputPath(config) == std::filesystem::path("/tmp/estimates/sapphire/S3E_Dormitory_1/alpha.tum"),
         "TUM path joins the configured directory and file");
}

void testTrajectoryPathWithoutPgoEnabled() {
  const auto path = writeConfig("sapphire_config_trajectory_without_pgo.toml", validConfig(9.80665, "[0.0, 0.0, 0.0, 1.0]") +
                                                                                   "[output]\n"
                                                                                   "trajectory_dir = \"/tmp/estimates\"\n"
                                                                                   "[pgo]\n"
                                                                                   "enabled = false\n");
  const auto config = sapphire::loadConfig(path);
  std::filesystem::remove(path);
  expect(!config.pgo.enabled, "pgo.enabled is not read");
  expect(config.output.trajectory_dir == "/tmp/estimates", "trajectory_dir loads without pgo.enabled");
}

void testMethodBProfileDoesNotNeedTheSwitch() {
  const auto path = writeConfig("sapphire_config_method_b_shape.toml",
                                "[imu]\n"
                                "gravity = 9.81\n"
                                "[methodB]\n"
                                "max_range_m = 12\n"
                                "map_range_m = 40\n"
                                "voxel_capacity = 1000\n"
                                "local_feedback = true\n"
                                "local_feedback_ba = false\n"
                                "gravity_aligned_output = true\n"
                                "enabled = true\n"
                                "map_directory = \"from-toml\"\n"
                                "[odometry]\n"
                                "voxel_size = 0.3\n"
                                "[pgo]\n"
                                "map_voxel_size = 0.5\n"
                                "[extrinsics.T_imu_lidar]\n"
                                "translation = [0.0, 0.0, 0.0]\n"
                                "rotation_xyzw = [0.0, 0.0, 0.0, 1.0]\n");
  const auto config = sapphire::loadConfig(path);
  std::filesystem::remove(path);
  expectNear(config.imu.init.gravity_mag, 9.81, "method B profile gravity");
  expectNear(config.methodB.max_range_m, 12.0, "method B profile max_range_m");
  expectNear(config.methodB.map_range_m, 40.0, "method B profile map_range_m");
  expect(config.methodB.voxel_capacity == 1000, "method B profile voxel_capacity");
  expect(config.methodB.local_feedback && !config.methodB.local_feedback_ba && config.methodB.gravity_aligned_output,
         "method B profile feedback flags");
  expect(!config.methodB.enabled, "methodB.enabled is not required and is not read");
  expect(config.methodB.map_directory.empty(), "methodB.map_directory is not read from TOML");
  expect(!config.pgo.enabled, "a method B profile does not need pgo.enabled");
  expectNear(config.pgo.map_voxel_size, 0.5, "method B profile map voxel size");
  expectNear(config.odometry.voxel_size, 0.3, "method B profile odometry voxel size");
}

struct RootProfile {
  const char* name;
  double gravity;
  double max_range_m;
  double map_range_m;
  bool local_feedback;
  bool local_feedback_ba;
  bool gravity_aligned_output;
  const char* time_field;
  const char* time_unit;
  const char* time_ref;
  double max_scan_duration;
  const char* trajectory_dir;
  const char* trajectory_file;
  double tx;
  double ty;
  double tz;
  double qx;
  double qy;
  double qz;
  double qw;
};

// Values Method B still reads. NCLT, HILTI 2022, and S3E Alpha come from the
// folded cfg_b profiles. Bob and Carol keep their own extrinsics and copy
// Alpha's Method B block. Profiles with no Method B reference use the code
// defaults for [methodB]. Mid-360 leaves LiDAR time classification automatic.
constexpr RootProfile kRootProfiles[] = {
    {"hilti_2022_handheld.toml", 9.80665, 0.0, 30.0, false, true, false, "timestamp", "s", "absolute", 0.2, "/workspace/results/hilti_2022/handheld",
     "trajectory.tum", -0.001, -0.00855, 0.055, 0.7071068, -0.7071068, 0.0, 0.0},
    {"hilti_2023_handheld.toml", 9.80665, 0.0, 30.0, false, true, false, "timestamp", "s", "absolute", 0.2, "/workspace/results/hilti_2023/handheld",
     "trajectory.tum", -0.00695046499029016, -0.006713481609220226, 0.04989346097032105, 0.7094397486399825, -0.7047651311547696, 0.001135774698382635,
     -0.0002509459564800096},
    {"hilti_2023_robot.toml", 9.80665, 0.0, 30.0, false, true, false, "timestamp", "s", "absolute", 0.2, "/workspace/results/hilti_2023/robot",
     "trajectory.tum", 0.13142294953901998, -0.010025172794813506, 0.010596745751955584, 0.9998293598004317, -0.0013952639907006768, 0.01800982181504198,
     0.0038666313045620346},
    {"mid360.toml", 9.80665, 0.0, 30.0, false, true, false, "auto", "auto", "auto", 0.5, "", "trajectory.tum", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0},
    {"nclt.toml", 9.8, 40.0, 30.0, true, false, true, "time", "s", "relative", 0.2, "", "trajectory.tum", 0.112, 0.176, -0.247, 0.00597961207123351,
     -0.003992138132931053, -0.7114202101992785, 0.702730098681293},
    {"s3e_alpha.toml", 9.79172227, 0.0, 80.0, true, false, true, "time", "s", "relative", 0.2, "/workspace/eval/estimates",
     "sapphire/S3E_Library_1/alpha.tum", 0.047665376129920, -0.144120962294238, 0.010086423805523, 0.00038180, 0.00468820, 0.01579472, 0.99986419},
    {"s3e_bob.toml", 9.79172227, 0.0, 80.0, true, false, true, "time", "s", "relative", 0.2, "/workspace/eval/estimates", "sapphire/S3E_Library_1/bob.tum",
     0.049603512631594, -0.092737045313503, 0.015313004887488, 0.00246397, 0.00864399, 0.00555991, 0.99994415},
    {"s3e_carol.toml", 9.79172227, 0.0, 80.0, true, false, true, "time", "s", "relative", 0.2, "/workspace/eval/estimates",
     "sapphire/S3E_Library_1/carol.tum", 0.007784371906518, -0.204024496061082, -0.029045411719168, -0.00824618, 0.01007824, 0.01099053, 0.99985481},
};

void expectRootProfile(const RootProfile& expected, const sapphire::Config& config) {
  const std::string profile = expected.name;
  expectCallerDefaults(config, profile);
  expect(config.pgo.enabled, profile + ": the mapping backend is active");
  expect(config.sensor.lidar.require_point_time, profile + ": scan time defaults to required");
  expectNear(config.imu.init.gravity_mag, expected.gravity, profile + ": gravity");
  expectNear(config.odometry.voxel_size, 0.25, profile + ": odometry.voxel_size");
  expectNear(config.odometry.crop_box.min_x, -0.5, profile + ": crop minimum X");
  expectNear(config.odometry.crop_box.min_y, -0.5, profile + ": crop minimum Y");
  expectNear(config.odometry.crop_box.min_z, -0.5, profile + ": crop minimum Z");
  expectNear(config.odometry.crop_box.max_x, 0.5, profile + ": crop maximum X");
  expectNear(config.odometry.crop_box.max_y, 0.5, profile + ": crop maximum Y");
  expectNear(config.odometry.crop_box.max_z, 0.5, profile + ": crop maximum Z");
  expectNear(config.methodB.max_range_m, expected.max_range_m, profile + ": methodB.max_range_m");
  expectNear(config.methodB.map_range_m, expected.map_range_m, profile + ": methodB.map_range_m");
  expect(config.methodB.voxel_capacity == 350000, profile + ": methodB.voxel_capacity");
  expect(config.methodB.local_feedback == expected.local_feedback, profile + ": methodB.local_feedback");
  expect(config.methodB.local_feedback_ba == expected.local_feedback_ba, profile + ": methodB.local_feedback_ba");
  expect(config.methodB.gravity_aligned_output == expected.gravity_aligned_output, profile + ": methodB.gravity_aligned_output");
  expectNear(config.pgo.map_voxel_size, 0.8, profile + ": pgo.map_voxel_size");
  expect(config.sensor.lidar.time_field == expected.time_field, profile + ": time_field");
  expect(config.sensor.lidar.time_unit == expected.time_unit, profile + ": time_unit");
  expect(config.sensor.lidar.time_ref == expected.time_ref, profile + ": time_ref");
  expectNear(config.sensor.lidar.max_scan_duration, expected.max_scan_duration, profile + ": max_scan_duration");
  expectNear(config.sensor.lidar.header_tolerance, 0.5, profile + ": header_tolerance");
  expect(config.output.map_directory == (profile == "nclt.toml" ? "nclt-method-b-map" : ""),
         profile + ": map archive root");
  expect(config.output.trajectory_dir == expected.trajectory_dir, profile + ": trajectory_dir");
  expect(config.output.trajectory_file == expected.trajectory_file, profile + ": trajectory_file");
  const Eigen::Quaterniond rotation(expected.qw, expected.qx, expected.qy, expected.qz);
  expect(config.extrinsics.T_imu_lidar.translation().isApprox(Eigen::Vector3d(expected.tx, expected.ty, expected.tz), 1e-9),
         profile + ": LiDAR translation");
  expect(config.extrinsics.T_imu_lidar.rotation().isApprox(rotation.normalized().toRotationMatrix(), 1e-9), profile + ": LiDAR rotation");
}

void testRootProfilesUseModuleLayout() {
  const std::filesystem::path cfg = std::filesystem::path(SAPPHIRE_SOURCE_DIR) / "cfg";
  expect(!std::filesystem::exists(cfg / "cfg_b"), "cfg/cfg_b must be deleted after the values are folded");
  int count = 0;
  for (const std::filesystem::directory_entry& entry : std::filesystem::directory_iterator(cfg)) {
    if (entry.path().extension() != ".toml") {
      continue;
    }
    ++count;
    const std::string name = entry.path().filename().string();
    const RootProfile* expected = nullptr;
    for (const RootProfile& profile : kRootProfiles) {
      if (name == profile.name) {
        expected = &profile;
        break;
      }
    }
    expect(expected != nullptr, name + ": unexpected root profile");
    const std::string active = activeToml(entry.path());
    for (const char* retired : {"[imu.init]", "[imu.noise]", "[odometry.observer]", "[odometry.eskf]", "[odometry.submap]", "[registration]",
                                "[methodB]", "[imu]", "fusion", "keyframe_", "accel_unit"}) {
      expect(active.find(retired) == std::string::npos, name + ": shipped profile still describes " + retired);
    }
    try {
      expectRootProfile(*expected, sapphire::loadConfig(entry.path()));
    } catch (const std::exception& error) {
      fail(name + ": " + error.what());
    }
  }
  expect(count == static_cast<int>(sizeof(kRootProfiles) / sizeof(kRootProfiles[0])), "every shipped root profile must load");
}

void testLegacyFrontendKeysStayIgnored() {
  const auto path = writeConfig("sapphire_config_legacy_frontend.toml",
                                validConfig(9.80665, "[0.0, 0.0, 0.0, 1.0]") +
                                    "[odometry]\n"
                                    "fusion = \"eskf\"\n"
                                    "voxel_size = 0.25\n"
                                    "[imu.init]\n"
                                    "min_samples = 10\n"
                                    "[odometry.observer]\n"
                                    "position_gain = 1.0\n"
                                    "[odometry.eskf]\n"
                                    "sigma_rotation = 0.02\n"
                                    "[odometry.submap]\n"
                                    "max_keyframes = 4\n"
                                    "[registration]\n"
                                    "type = \"VGICP\"\n"
                                    "[registration.gicp]\n"
                                    "max_iterations = 8\n"
                                    "[sensor.imu]\n"
                                    "accel_unit = \"g\"\n"
                                    "[sensor.lidar]\n"
                                    "require_point_time = false\n"
                                    "time_field = \"timestamp\"\n"
                                    "[methodB]\n"
                                    "enabled = true\n"
                                    "map_directory = \"from-toml\"\n"
                                    "[pgo]\n"
                                    "enabled = true\n"
                                    "keyframe_distance = 1.5\n"
                                    "[pgo.occupancy]\n"
                                    "enabled = true\n"
                                    "resolution = 0.2\n");
  const auto config = sapphire::loadConfig(path);
  std::filesystem::remove(path);
  expectCallerDefaults(config, "legacy fixture");
  expect(!config.pgo.enabled, "legacy pgo.enabled remains ignored");
  expect(config.sensor.lidar.time_field == "timestamp", "require_point_time does not change the time field");
  expect(!config.sensor.lidar.require_point_time, "the explicit point-time policy is loaded");
  expectNear(config.odometry.voxel_size, 0.25, "a legacy fusion key does not block the voxel size");
  expectNear(config.methodB.map_range_m, 30.0, "ignored legacy keys leave Method B defaults");
}

void testTrajectoryFileMustStayRelative() {
  const auto path = writeConfig("sapphire_config_bad_trajectory_file.toml", validConfig(9.80665, "[0.0, 0.0, 0.0, 1.0]") +
                                                                                "[output]\n"
                                                                                "trajectory_dir = \"/tmp/estimates\"\n"
                                                                                "trajectory_file = \"../alpha.tum\"\n");
  bool threw = false;
  try {
    (void)sapphire::loadConfig(path);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  std::filesystem::remove(path);
  expect(threw, "trajectory_file must not escape trajectory_dir");
}

void expectSchemaError(const std::string& contents, const std::string& filename, const std::string& needle, const std::string& path_in_message,
                       const std::string& detail) {
  const auto path = writeConfig(filename, contents);
  bool threw = false;
  std::string message;
  try {
    (void)sapphire::loadConfig(path);
  } catch (const std::runtime_error& error) {
    threw = true;
    message = error.what();
  }
  std::filesystem::remove(path);
  expect(threw, needle + " must be rejected");
  const auto at = contents.find(needle);
  expect(at != std::string::npos, "fixture must contain " + needle);
  int line = 1;
  for (size_t i = 0; i < at; ++i) {
    if (contents[i] == '\n') {
      ++line;
    }
  }
  expect(message.find(path_in_message) != std::string::npos, "the error must name " + path_in_message);
  expect(message.find(detail) != std::string::npos, "the error must say " + detail);
  expect(message.find("line " + std::to_string(line)) != std::string::npos, "the error must include the TOML line of " + needle);
}

void testWrongOptionalTypeRejected() {
  const std::string contents = validConfig(9.80665, "[0.0, 0.0, 0.0, 1.0]") +
                               "[methodB]\n"
                               "local_feedback = \"true\"\n";
  expectSchemaError(contents, "sapphire_config_method_b_feedback_string.toml", "local_feedback = \"true\"", "methodB.local_feedback", "boolean");
}

void testRetiredOccupancySectionIgnored() {
  const auto path = writeConfig("sapphire_config_retired_occupancy.toml", validConfig(9.80665, "[0.0, 0.0, 0.0, 1.0]") +
                                                                             "[pgo.occupancy]\n"
                                                                             "enabled = \"yes\"\n"
                                                                             "resolution = true\n"
                                                                             "extra = 1\n");
  const auto config = sapphire::loadConfig(path);
  std::filesystem::remove(path);
  expectNear(config.pgo.map_voxel_size, 0.8, "retired occupancy keys do not block loading");
}

void testUnknownKeyRejected() {
  const std::string contents = validConfig(9.80665, "[0.0, 0.0, 0.0, 1.0]") +
                               "[pgo]\n"
                               "enable = true\n";
  expectSchemaError(contents, "sapphire_config_pgo_enable_typo.toml", "enable = true", "pgo.enable", "unknown TOML key");
}

void testLidarTimeSessionCopiesSchema() {
  sapphire::Config config;
  config.sensor.lidar.time_field = "timestamp";
  config.sensor.lidar.time_unit = "ns";
  config.sensor.lidar.time_ref = "relative";
  config.sensor.lidar.max_scan_duration = 0.2;
  config.sensor.lidar.header_tolerance = 0.25;

  const sapphire::sensor::LidarTimeSession session = sapphire::makeLidarTimeSession(config.sensor.lidar);
  expect(session.config().time_field == "timestamp", "session copies time_field");
  expect(session.config().time_unit == "ns", "session copies time_unit");
  expect(session.config().time_ref == "relative", "session copies time_ref");
  expectNear(session.config().max_scan_duration, 0.2, "session copies max_scan_duration");
  expectNear(session.config().header_tolerance, 0.25, "session copies header_tolerance");
  expect(!session.locked(), "a new session is not locked");

  const sapphire::sensor::DecodeConfig decode;
  const sapphire::Config defaults;
  expect(decode.time_field == defaults.sensor.lidar.time_field && decode.time_unit == defaults.sensor.lidar.time_unit &&
             decode.time_ref == defaults.sensor.lidar.time_ref,
         "decode and schema time strings share defaults");
  expectNear(decode.max_scan_duration, defaults.sensor.lidar.max_scan_duration, "decode and schema share max_scan_duration");
  expectNear(decode.header_tolerance, defaults.sensor.lidar.header_tolerance, "decode and schema share header_tolerance");
}

void testModuleLayoutConsumesOptions() {
  const auto path = writeConfig("sapphire_config_module_layout.toml", R"(
[io]
map_directory = "/data/maps"
global_map_voxel_size = 0.6
[odometry]
voxel_capacity = 1200
enable_map_feedback = true
map_feedback_ba = true
[submap]
min_voxel_num = 85
min_frames = 24
max_range_m = 27.0
max_deformation_m = 0.07
[submap.ba]
min_frames = 9
min_planes = 21
max_iterations = 5
relative_cost_tolerance = 2e-6
[pgo]
enabled = true
relinearize_threshold = 0.11
relinearize_skip = 6
[pgo.loop_closure]
enabled = false
local_search_radius_m = 16.0
local_departure_radius_m = 24.0
local_max_candidates = 4
local_min_overlap = 0.46
global_search_radius_min_m = 21.0
global_search_radius_max_m = 82.0
global_search_radius_growth = 0.02
global_departure_radius_m = 28.0
global_max_candidates = 10
fft_min_score = 0.13
fft_min_ambiguity = 1.2
global_min_overlap = 0.55
global_max_rms_m = 0.09
global_refine_updates = 4
[pgo.occupancy]
enabled = false
[sensor.lidar]
require_point_time = false
max_range_m = 38.0
[sensor.imu]
gravity = 9.81
gyro_var = 0.02
accel_var = 0.03
gyro_bias_var = 0.0002
accel_bias_var = 0.0003
[extrinsics.T_imu_lidar]
translation = [0, 0, 0]
rotation_xyzw = [0, 0, 0, 1]
)");
  const auto config = sapphire::loadConfig(path);
  std::filesystem::remove(path);
  expect(config.output.map_directory == "/data/maps", "io.map_directory is used");
  expectNear(config.pgo.map_voxel_size, 0.6, "io.global_map_voxel_size is used");
  expect(config.methodB.voxel_capacity == 1200, "odometry.voxel_capacity is used");
  expect(config.methodB.local_feedback && config.methodB.local_feedback_ba, "feedback controls are used");
  expectNear(config.methodB.map_range_m, 27.0, "submap range is used");
  expectNear(config.methodB.max_range_m, 38.0, "LiDAR input range is used");
  const auto& submap = config.submap;
  expect(submap.min_voxel_num == 85 && submap.min_frames == 24, "submap frame and voxel counts are used");
  expectNear(submap.max_deformation_m, 0.07, "compression deformation limit is used");
  expect(submap.ba.min_frames == 9 && submap.ba.min_planes == 21 && submap.ba.max_iterations == 5, "BA limits are used");
  expectNear(submap.ba.relative_cost_tolerance, 2e-6, "BA tolerance is used");
  expectNear(config.pgo.relinearize_threshold, 0.11, "iSAM2 threshold is used");
  expect(config.pgo.relinearize_skip == 6, "iSAM2 interval is used");
  const auto& loop = config.pgo.loop_closure;
  expect(!loop.enabled && loop.local_max_candidates == 4 && loop.global_max_candidates == 10 && loop.global_refine_updates == 4,
         "loop switch and counts are used");
  expectNear(loop.local_search_radius_m, 16.0, "local loop radius");
  expectNear(loop.local_departure_radius_m, 24.0, "local departure radius");
  expectNear(loop.local_min_overlap, 0.46, "local overlap");
  expectNear(loop.global_search_radius_min_m, 21.0, "global minimum radius");
  expectNear(loop.global_search_radius_max_m, 82.0, "global maximum radius");
  expectNear(loop.global_search_radius_growth, 0.02, "global radius growth");
  expectNear(loop.global_departure_radius_m, 28.0, "global departure radius");
  expectNear(loop.fft_min_score, 0.13, "FFT score");
  expectNear(loop.fft_min_ambiguity, 1.2, "FFT ambiguity");
  expectNear(loop.global_min_overlap, 0.55, "global overlap");
  expectNear(loop.global_max_rms_m, 0.09, "global RMS");
  expectNear(config.imu.init.gravity_mag, 9.81, "IMU gravity");
  expectNear(config.imu.noise.gyro_var, 0.02, "gyro noise");
  expectNear(config.imu.noise.accel_var, 0.03, "accelerometer noise");
  expectNear(config.imu.noise.gyro_bias_var, 0.0002, "gyro bias noise");
  expectNear(config.imu.noise.accel_bias_var, 0.0003, "accelerometer bias noise");
  expect(!sapphire::makeLidarTimeSession(config.sensor.lidar).config().require_point_time, "decode uses the point-time policy");
}

void testModuleLayoutRejectsUnavailableModes() {
  const std::string required = R"(
[sensor.imu]
gravity = 9.8
[extrinsics.T_imu_lidar]
translation = [0, 0, 0]
rotation_xyzw = [0, 0, 0, 1]
)";
  const auto reject = [&](const std::string& fields, const std::string& key) {
    const auto path = writeConfig("sapphire_config_unavailable_mode.toml", required + fields);
    bool rejected = false;
    try {
      (void)sapphire::loadConfig(path);
    } catch (const std::invalid_argument& e) {
      rejected = std::string(e.what()).find(key) != std::string::npos;
    }
    std::filesystem::remove(path);
    expect(rejected, key + ": unavailable setting gets an explicit error");
  };
  reject("[pgo]\nenabled = false\n", "pgo.enabled");
  reject("[pgo.occupancy]\nenabled = true\n", "pgo.occupancy.enabled");
}

void testMissingFieldRejected() {
  const auto path = writeConfig("sapphire_config_missing_field.toml", "[imu]\ngravity = 9.80665\n");
  bool threw = false;
  try {
    (void)sapphire::loadConfig(path);
  } catch (const std::runtime_error&) {
    threw = true;
  }
  std::filesystem::remove(path);
  expect(threw, "missing required fields must be rejected");
}

}  // namespace

int main() {
  testSensorLidarDefaultsWithoutSection();
  testLegacyAccelUnitIgnored();
  testTrajectoryOutputPath();
  testTrajectoryPathWithoutPgoEnabled();
  testMethodBProfileDoesNotNeedTheSwitch();
  testRootProfilesUseModuleLayout();
  testLegacyFrontendKeysStayIgnored();
  testTrajectoryFileMustStayRelative();
  testProjectConfig();
  testQuaternionNormalization();
  testInvalidGravityRejected();
  testWrongOptionalTypeRejected();
  testRetiredOccupancySectionIgnored();
  testUnknownKeyRejected();
  testLidarTimeSessionCopiesSchema();
  testModuleLayoutConsumesOptions();
  testModuleLayoutRejectsUnavailableModes();
  testMissingFieldRejected();
  std::cout << "All config tests passed\n";
  return EXIT_SUCCESS;
}
