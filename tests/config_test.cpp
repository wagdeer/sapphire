#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sapphire/config.hpp>
#include <stdexcept>
#include <string>
#include <vector>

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

void expectSameAlgorithm(const sapphire::Config& reference, const sapphire::Config& candidate, const std::string& profile) {
  const auto same = [&profile](bool condition, const std::string& field) { expect(condition, profile + ": non-uniform algorithm field " + field); };
  expectNear(candidate.odometry.voxel_size, reference.odometry.voxel_size, profile + ": odometry.voxel_size must match");
  expectNear(candidate.methodB.max_range_m, reference.methodB.max_range_m, profile + ": methodB.max_range_m must match");
  expectNear(candidate.methodB.map_range_m, reference.methodB.map_range_m, profile + ": methodB.map_range_m must match");
  same(candidate.methodB.voxel_capacity == reference.methodB.voxel_capacity, "methodB.voxel_capacity");
  same(candidate.methodB.local_feedback == reference.methodB.local_feedback, "methodB.local_feedback");
  same(candidate.methodB.local_feedback_ba == reference.methodB.local_feedback_ba, "methodB.local_feedback_ba");
  same(candidate.methodB.gravity_aligned_output == reference.methodB.gravity_aligned_output, "methodB.gravity_aligned_output");
  expect(candidate.methodB.map_directory.empty(), profile + ": map directory is not read from TOML");
  expect(!candidate.methodB.enabled, profile + ": methodB.enabled is not a switch");
  expect(!candidate.pgo.enabled, profile + ": pgo.enabled is not read");
  expectNear(candidate.pgo.map_voxel_size, reference.pgo.map_voxel_size, profile + ": pgo.map_voxel_size must match");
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
  expect(config.methodB.map_directory.empty(), "map directory is not read from TOML");
  expect(!config.pgo.enabled, "pgo.enabled is not read");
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

constexpr auto kNcltProfile = "nclt.toml";

void testShippedProfilesLoad() {
  const std::filesystem::path cfg = std::filesystem::path(SAPPHIRE_SOURCE_DIR) / "cfg";
  int count = 0;
  std::vector<sapphire::Config> configs;
  for (const std::filesystem::directory_entry& entry : std::filesystem::directory_iterator(cfg)) {
    // NCLT is checked against its Method B profile below.
    if (entry.path().extension() != ".toml" || entry.path().filename() == kNcltProfile) {
      continue;
    }
    try {
      const sapphire::Config loaded = sapphire::loadConfig(entry.path());
      if (!configs.empty()) {
        expectSameAlgorithm(configs.front(), loaded, entry.path().filename().string());
      }
      configs.push_back(loaded);
    } catch (const std::exception& error) {
      fail(entry.path().filename().string() + ": " + error.what());
    }
    ++count;
  }
  expect(count == 9, "every shipped profile must load");
  expect(configs.size() == 9, "every shipped algorithm config must compare");
}

void testMethodBProfiles() {
  const auto cfg = std::filesystem::path(SAPPHIRE_SOURCE_DIR) / "cfg";
  for (const auto* profile : {kNcltProfile, "hilti_2022_handheld.toml", "s3e_alpha.toml"}) {
    const auto main = sapphire::loadConfig(cfg / profile);
    const auto method_b = sapphire::loadConfig(cfg / "cfg_b" / profile);
    expect(!main.methodB.enabled && !method_b.methodB.enabled, "methodB.enabled is not a switch");
    expect(!main.pgo.enabled && !method_b.pgo.enabled, "pgo.enabled is not read");
    expect(main.methodB.map_directory.empty() && method_b.methodB.map_directory.empty(), "map directory is not read from TOML");
    expectNear(method_b.imu.init.gravity_mag, main.imu.init.gravity_mag, "shared gravity");
    if (std::string(profile) == kNcltProfile) {
      expectNear(method_b.methodB.max_range_m, 40.0, "nclt methodB max_range_m");
      expect(method_b.methodB.local_feedback && !method_b.methodB.local_feedback_ba && method_b.methodB.gravity_aligned_output,
             "nclt methodB feedback flags");
    } else if (std::string(profile) == "s3e_alpha.toml") {
      expectNear(method_b.methodB.map_range_m, 80.0, "s3e methodB map_range_m");
      expect(method_b.methodB.local_feedback && !method_b.methodB.local_feedback_ba && method_b.methodB.gravity_aligned_output,
             "s3e methodB feedback flags");
    } else {
      expectNear(method_b.methodB.max_range_m, 0.0, "hilti methodB max_range_m default");
      expectNear(method_b.methodB.map_range_m, 30.0, "hilti methodB map_range_m default");
      expect(!method_b.methodB.local_feedback && method_b.methodB.local_feedback_ba && !method_b.methodB.gravity_aligned_output,
             "hilti methodB feedback defaults");
    }
    const auto& main_box = main.odometry.crop_box;
    const auto& method_box = method_b.odometry.crop_box;
    expectNear(method_box.min_x, main_box.min_x, "shared crop minimum X");
    expectNear(method_box.min_y, main_box.min_y, "shared crop minimum Y");
    expectNear(method_box.min_z, main_box.min_z, "shared crop minimum Z");
    expectNear(method_box.max_x, main_box.max_x, "shared crop maximum X");
    expectNear(method_box.max_y, main_box.max_y, "shared crop maximum Y");
    expectNear(method_box.max_z, main_box.max_z, "shared crop maximum Z");
    expect(method_b.extrinsics.T_imu_lidar.matrix().isApprox(main.extrinsics.T_imu_lidar.matrix()), "shared LiDAR extrinsics");
  }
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

  const sapphire::sensor::IngestConfig ingest;
  const sapphire::Config defaults;
  expect(ingest.time_field == defaults.sensor.lidar.time_field && ingest.time_unit == defaults.sensor.lidar.time_unit &&
             ingest.time_ref == defaults.sensor.lidar.time_ref,
         "ingest and schema time strings share defaults");
  expectNear(ingest.max_scan_duration, defaults.sensor.lidar.max_scan_duration, "ingest and schema share max_scan_duration");
  expectNear(ingest.header_tolerance, defaults.sensor.lidar.header_tolerance, "ingest and schema share header_tolerance");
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
  testShippedProfilesLoad();
  testMethodBProfiles();
  testTrajectoryFileMustStayRelative();
  testProjectConfig();
  testQuaternionNormalization();
  testInvalidGravityRejected();
  testWrongOptionalTypeRejected();
  testRetiredOccupancySectionIgnored();
  testUnknownKeyRejected();
  testLidarTimeSessionCopiesSchema();
  testMissingFieldRejected();
  std::cout << "All config tests passed\n";
  return EXIT_SUCCESS;
}
