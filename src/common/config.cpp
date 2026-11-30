#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <optional>
#include <sapphire/common/config.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <toml++/toml.hpp>
#include <unordered_set>

namespace sapphire {
namespace {

struct ParseContext {
  std::unordered_set<std::string> known;
};

using NodeView = toml::node_view<toml::node>;

void remember(ParseContext& ctx, const char* path) { ctx.known.insert(path); }

[[noreturn]] void throwFieldType(const toml::node& node, const char* path, const char* expected) {
  std::ostringstream message;
  message << "TOML field " << path << " at line " << node.source().begin.line << " must be " << expected;
  throw std::runtime_error(message.str());
}

[[noreturn]] void throwUnknownKey(const toml::node& node, const std::string& path) {
  std::ostringstream message;
  message << "unknown TOML key '" << path << "' at line " << node.source().begin.line;
  throw std::runtime_error(message.str());
}

[[noreturn]] void throwMissing(const char* path) { throw std::runtime_error(std::string("missing required TOML field: ") + path); }

std::optional<double> optionalNumber(ParseContext& ctx, const NodeView& node, const char* path) {
  remember(ctx, path);
  if (!node) {
    return std::nullopt;
  }
  if (!node.is_number()) {
    throwFieldType(*node.node(), path, "a number");
  }
  const auto value = node.value<double>();
  if (!value.has_value()) {
    throwFieldType(*node.node(), path, "a number");
  }
  return value;
}

std::optional<int> optionalInt(ParseContext& ctx, const NodeView& node, const char* path) {
  remember(ctx, path);
  if (!node) {
    return std::nullopt;
  }
  if (!node.is_integer()) {
    throwFieldType(*node.node(), path, "an integer");
  }
  const auto value = node.value_exact<int64_t>();
  if (!value.has_value() || *value < static_cast<int64_t>(std::numeric_limits<int>::min()) ||
      *value > static_cast<int64_t>(std::numeric_limits<int>::max())) {
    throwFieldType(*node.node(), path, "an integer");
  }
  return static_cast<int>(*value);
}

std::optional<bool> optionalBool(ParseContext& ctx, const NodeView& node, const char* path) {
  remember(ctx, path);
  if (!node) {
    return std::nullopt;
  }
  if (!node.is_boolean()) {
    throwFieldType(*node.node(), path, "a boolean");
  }
  const auto value = node.value_exact<bool>();
  if (!value.has_value()) {
    throwFieldType(*node.node(), path, "a boolean");
  }
  return value;
}

std::optional<std::string> optionalString(ParseContext& ctx, const NodeView& node, const char* path) {
  remember(ctx, path);
  if (!node) {
    return std::nullopt;
  }
  if (!node.is_string()) {
    throwFieldType(*node.node(), path, "a string");
  }
  const auto value = node.value_exact<std::string>();
  if (!value.has_value()) {
    throwFieldType(*node.node(), path, "a string");
  }
  return value;
}

double readNumberElement(const toml::node& element, const char* path) {
  if (!element.is_number()) {
    throwFieldType(element, path, "a number");
  }
  const auto value = element.value<double>();
  if (!value.has_value()) {
    throwFieldType(element, path, "a number");
  }
  return *value;
}

const toml::array& requireNumericArray(ParseContext& ctx, const NodeView& node, const char* path, size_t length) {
  remember(ctx, path);
  if (!node) {
    throwMissing(path);
  }
  if (!node.is_array() || node.as_array() == nullptr || node.as_array()->size() != length) {
    std::ostringstream message;
    message << "TOML field " << path << " at line " << node.node()->source().begin.line << " must be a numeric array of length " << length;
    throw std::runtime_error(message.str());
  }
  return *node.as_array();
}

Eigen::Vector3d requiredVector3(ParseContext& ctx, const NodeView& node, const char* path) {
  const toml::array& array = requireNumericArray(ctx, node, path, 3);
  Eigen::Vector3d result;
  for (size_t i = 0; i < 3; ++i) {
    result[static_cast<Eigen::Index>(i)] = readNumberElement(array[i], path);
  }
  return result;
}

Eigen::Quaterniond requiredQuaternionXyzw(ParseContext& ctx, const NodeView& node, const char* path) {
  const toml::array& array = requireNumericArray(ctx, node, path, 4);
  double values[4]{};
  for (size_t i = 0; i < 4; ++i) {
    values[i] = readNumberElement(array[i], path);
  }

  Eigen::Quaterniond quaternion(values[3], values[0], values[1], values[2]);
  if (!quaternion.coeffs().allFinite() || quaternion.norm() < 1e-12) {
    std::ostringstream message;
    message << "TOML field " << path << " at line " << node.node()->source().begin.line << " is non-finite or has zero norm";
    throw std::runtime_error(message.str());
  }
  quaternion.normalize();
  return quaternion;
}

bool isKnownTable(const ParseContext& ctx, const std::string& path) {
  const std::string prefix = path + ".";
  for (const std::string& field : ctx.known) {
    if (field.compare(0, prefix.size(), prefix) == 0) {
      return true;
    }
  }
  return false;
}

bool under(const std::string& path, const char* prefix) {
  const std::string root(prefix);
  return path == root || (path.size() > root.size() && path.compare(0, root.size(), root) == 0 && path[root.size()] == '.');
}

// Obsolete keys accepted for profiles written against earlier releases.
bool isLegacyIgnored(const std::string& path) {
  if (under(path, "imu.init") || under(path, "imu.noise") || under(path, "odometry.observer") || under(path, "odometry.eskf") ||
      under(path, "odometry.submap") || under(path, "registration") || path == "sensor.imu.accel_unit" || path == "odometry.fusion" ||
      path == "methodB.enabled" || path == "methodB.map_directory") {
    return true;
  }
  static constexpr const char* kPgoLegacy[] = {
      "pgo.enabled",
      "pgo.keyframe_distance",
      "pgo.keyframe_rotation",
      "pgo.loop_min_time_separation",
      "pgo.loop_min_travel_distance",
      "pgo.loop_max_rotation",
      "pgo.loop_search_radius",
      "pgo.loop_search_stride",
      "pgo.target_frame_count",
      "pgo.source_voxel_size",
      "pgo.target_voxel_size",
      "pgo.source_travel_radius_m",
      "pgo.source_max_range_m",
      "pgo.source_max_frames",
      "pgo.lidar_min_inliers",
      "pgo.lidar_max_iterations",
      "pgo.lidar_max_correspondence_m",
      "pgo.lidar_min_overlap",
      "pgo.lidar_max_fitness_m2",
      "pgo.lidar_translation_sigma_m",
      "pgo.lidar_rotation_sigma_rad",
      "pgo.max_constraint_error_sigma",
      "pgo.update_period_sec",
      "pgo.map_frame_stride",
  };
  for (const char* key : kPgoLegacy) {
    if (path == key) return true;
  }
  return false;
}

// Retired occupancy-grid keys. Root profiles still contain [pgo.occupancy].
// They are not stored. Other unknown keys stay rejected.
bool isRetiredOccupancy(const std::string& path) { return under(path, "pgo.occupancy"); }

void rejectUnknownKeys(const ParseContext& ctx, const toml::table& table, const std::string& prefix = {}) {
  for (auto&& [key, node] : table) {
    const std::string path = prefix.empty() ? std::string(key.str()) : prefix + "." + std::string(key.str());
    if (isLegacyIgnored(path) || isRetiredOccupancy(path)) continue;
    if (node.is_table()) {
      if (!isKnownTable(ctx, path)) {
        throwUnknownKey(node, path);
      }
      rejectUnknownKeys(ctx, *node.as_table(), path);
      continue;
    }
    if (ctx.known.count(path) == 0) {
      throwUnknownKey(node, path);
    }
  }
}

void requireFiniteNonnegative(double value, const char* name) {
  if (!std::isfinite(value) || value < 0.0) {
    throw std::invalid_argument(std::string(name) + " must be finite and nonnegative");
  }
}

void requireFinitePositive(double value, const char* name) {
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be finite and positive");
  }
}

void requireRelativeTrajectoryFile(const std::string& file) {
  const std::filesystem::path path(file);
  const bool has_parent_escape = [&path]() {
    for (const std::filesystem::path& part : path) {
      if (part == "..") {
        return true;
      }
    }
    return false;
  }();
  if (file.empty() || path.is_absolute() || !path.has_filename() || path.filename() == "." || path.filename() == ".." || has_parent_escape) {
    throw std::invalid_argument(
        "output.trajectory_file must be a relative path inside "
        "output.trajectory_dir");
  }
}

bool isAllowedChoice(const std::string& value, const char* const* allowed) {
  for (const char* const* item = allowed; *item != nullptr; ++item) {
    if (value == *item) {
      return true;
    }
  }
  return false;
}

[[noreturn]] void throwChoice(const char* name, const char* const* allowed) {
  std::ostringstream message;
  message << name << " must be one of:";
  for (const char* const* item = allowed; *item != nullptr; ++item) {
    message << ' ' << *item;
  }
  throw std::invalid_argument(message.str());
}

// Scalar schema. Each TOML key is one row: the loader assigns it, and the
// same row carries the range or choice check. Cross-field rules stay in
// validateConfig because one message covers more than one key.
enum class NumberRule {
  None,
  Positive,
  Nonnegative,
  UnitInterval,
};

enum class IntRule {
  None,
  Positive,
};

struct NumberField {
  const char* path;
  void (*set)(Config&, double);
  double (*get)(const Config&);
  NumberRule rule;
};

struct IntField {
  const char* path;
  void (*set)(Config&, int);
  int (*get)(const Config&);
  IntRule rule;
};

struct BoolField {
  const char* path;
  void (*set)(Config&, bool);
};

struct StringField {
  const char* path;
  void (*set)(Config&, const std::string&);
  const std::string& (*get)(const Config&);
  const char* const* choices;
  const char* reject_message;
};

#define OPT(path, member, rule)                                                                                    \
  NumberField {                                                                                                    \
    path, [](Config& config, double value) { config.member = value; }, [](const Config& config) { return config.member; }, rule \
  }

#define INT(path, member, rule)                                                                                              \
  IntField {                                                                                                                 \
    path, [](Config& config, int value) { config.member = value; }, [](const Config& config) { return config.member; }, rule \
  }

#define BOOL_FIELD(path, member)                                    \
  BoolField {                                                       \
    path, [](Config& config, bool value) { config.member = value; } \
  }

#define STR(path, member, choices, reject_message)                                                        \
  StringField {                                                                                           \
    path, [](Config& config, const std::string& value) { config.member = value; },                        \
        [](const Config& config) -> const std::string& { return config.member; }, choices, reject_message \
  }

const NumberField kNumbers[] = {
    OPT("imu.gravity", imu.init.gravity_mag, NumberRule::None),
    OPT("sensor.imu.gravity", imu.init.gravity_mag, NumberRule::Positive),
    OPT("sensor.imu.gyro_var", imu.noise.gyro_var, NumberRule::Nonnegative),
    OPT("sensor.imu.accel_var", imu.noise.accel_var, NumberRule::Nonnegative),
    OPT("sensor.imu.gyro_bias_var", imu.noise.gyro_bias_var, NumberRule::Nonnegative),
    OPT("sensor.imu.accel_bias_var", imu.noise.accel_bias_var, NumberRule::Nonnegative),

    OPT("odometry.voxel_size", odometry.voxel_size, NumberRule::Positive),
    // Finite and ordered as a group in validateConfig.
    OPT("odometry.crop_box.min_x", odometry.crop_box.min_x, NumberRule::None),
    OPT("odometry.crop_box.min_y", odometry.crop_box.min_y, NumberRule::None),
    OPT("odometry.crop_box.min_z", odometry.crop_box.min_z, NumberRule::None),
    OPT("odometry.crop_box.max_x", odometry.crop_box.max_x, NumberRule::None),
    OPT("odometry.crop_box.max_y", odometry.crop_box.max_y, NumberRule::None),
    OPT("odometry.crop_box.max_z", odometry.crop_box.max_z, NumberRule::None),

    OPT("pgo.map_voxel_size", pgo.map_voxel_size, NumberRule::None),
    OPT("io.global_map_voxel_size", pgo.map_voxel_size, NumberRule::Positive),

    OPT("methodB.max_range_m", methodB.max_range_m, NumberRule::None),
    OPT("methodB.map_range_m", methodB.map_range_m, NumberRule::None),
    OPT("submap.max_range_m", methodB.map_range_m, NumberRule::Positive),
    OPT("submap.max_deformation_m", submap.max_deformation_m, NumberRule::Nonnegative),
    OPT("submap.ba.relative_cost_tolerance", submap.ba.relative_cost_tolerance, NumberRule::Nonnegative),
    OPT("pgo.relinearize_threshold", pgo.relinearize_threshold, NumberRule::Nonnegative),
    OPT("pgo.loop_closure.local_search_radius_m", pgo.loop_closure.local_search_radius_m, NumberRule::Positive),
    OPT("pgo.loop_closure.local_departure_radius_m", pgo.loop_closure.local_departure_radius_m, NumberRule::Positive),
    OPT("pgo.loop_closure.local_min_overlap", pgo.loop_closure.local_min_overlap, NumberRule::UnitInterval),
    OPT("pgo.loop_closure.global_search_radius_min_m", pgo.loop_closure.global_search_radius_min_m, NumberRule::Positive),
    OPT("pgo.loop_closure.global_search_radius_max_m", pgo.loop_closure.global_search_radius_max_m, NumberRule::Positive),
    OPT("pgo.loop_closure.global_search_radius_growth", pgo.loop_closure.global_search_radius_growth, NumberRule::Nonnegative),
    OPT("pgo.loop_closure.global_departure_radius_m", pgo.loop_closure.global_departure_radius_m, NumberRule::Positive),
    OPT("pgo.loop_closure.fft_min_score", pgo.loop_closure.fft_min_score, NumberRule::UnitInterval),
    OPT("pgo.loop_closure.fft_min_ambiguity", pgo.loop_closure.fft_min_ambiguity, NumberRule::Positive),
    OPT("pgo.loop_closure.global_min_overlap", pgo.loop_closure.global_min_overlap, NumberRule::UnitInterval),
    OPT("pgo.loop_closure.global_max_rms_m", pgo.loop_closure.global_max_rms_m, NumberRule::Positive),
    OPT("sensor.lidar.max_range_m", methodB.max_range_m, NumberRule::Nonnegative),
    OPT("sensor.lidar.max_scan_duration", sensor.lidar.max_scan_duration, NumberRule::Positive),
    OPT("sensor.lidar.header_tolerance", sensor.lidar.header_tolerance, NumberRule::Nonnegative),
};

const IntField kInts[] = {
    INT("methodB.voxel_capacity", methodB.voxel_capacity, IntRule::None),
    INT("odometry.voxel_capacity", methodB.voxel_capacity, IntRule::Positive),
    INT("submap.min_voxel_num", submap.min_voxel_num, IntRule::Positive),
    INT("submap.min_frames", submap.min_frames, IntRule::Positive),
    INT("submap.ba.min_frames", submap.ba.min_frames, IntRule::Positive),
    INT("submap.ba.min_planes", submap.ba.min_planes, IntRule::Positive),
    INT("submap.ba.max_iterations", submap.ba.max_iterations, IntRule::Positive),
    INT("pgo.relinearize_skip", pgo.relinearize_skip, IntRule::Positive),
    INT("pgo.loop_closure.local_max_candidates", pgo.loop_closure.local_max_candidates, IntRule::Positive),
    INT("pgo.loop_closure.global_max_candidates", pgo.loop_closure.global_max_candidates, IntRule::Positive),
    INT("pgo.loop_closure.global_refine_updates", pgo.loop_closure.global_refine_updates, IntRule::None),
};

const BoolField kBools[] = {
    BOOL_FIELD("methodB.local_feedback", methodB.local_feedback),
    BOOL_FIELD("methodB.local_feedback_ba", methodB.local_feedback_ba),
    BOOL_FIELD("methodB.gravity_aligned_output", methodB.gravity_aligned_output),
    BOOL_FIELD("odometry.enable_map_feedback", methodB.local_feedback),
    BOOL_FIELD("odometry.map_feedback_ba", methodB.local_feedback_ba),
    BOOL_FIELD("io.gravity_aligned_output", methodB.gravity_aligned_output),
    BOOL_FIELD("pgo.loop_closure.enabled", pgo.loop_closure.enabled),
    BOOL_FIELD("sensor.lidar.require_point_time", sensor.lidar.require_point_time),
};

const StringField kStrings[] = {
    STR("sensor.lidar.time_field", sensor.lidar.time_field, sensor::timeFieldChoices(), nullptr),
    STR("sensor.lidar.time_unit", sensor.lidar.time_unit, sensor::timeUnitChoices(), nullptr),
    STR("sensor.lidar.time_ref", sensor.lidar.time_ref, sensor::timeRefChoices(), nullptr),
    STR("output.map_directory", output.map_directory, nullptr, nullptr),
    STR("io.map_directory", output.map_directory, nullptr, nullptr),
    STR("output.trajectory_dir", output.trajectory_dir, nullptr, nullptr),
    STR("output.trajectory_file", output.trajectory_file, nullptr, nullptr),
};

#undef OPT
#undef INT
#undef BOOL_FIELD
#undef STR

void applyNumberRule(const NumberField& field, double value) {
  switch (field.rule) {
    case NumberRule::None:
      break;
    case NumberRule::Positive:
      requireFinitePositive(value, field.path);
      break;
    case NumberRule::Nonnegative:
      requireFiniteNonnegative(value, field.path);
      break;
    case NumberRule::UnitInterval:
      if (!std::isfinite(value) || value <= 0.0 || value > 1.0) {
        throw std::invalid_argument(std::string(field.path) + " must be in (0, 1]");
      }
      break;
  }
}

void loadSchema(ParseContext& ctx, toml::table& root, Config& config) {
  for (const BoolField& field : kBools) {
    const NodeView node = root.at_path(field.path);
    if (const auto value = optionalBool(ctx, node, field.path)) {
      field.set(config, *value);
    }
  }
  for (const NumberField& field : kNumbers) {
    const NodeView node = root.at_path(field.path);
    if (const auto value = optionalNumber(ctx, node, field.path)) {
      field.set(config, *value);
    }
  }
  for (const IntField& field : kInts) {
    const NodeView node = root.at_path(field.path);
    if (const auto value = optionalInt(ctx, node, field.path)) {
      field.set(config, *value);
    }
  }
  for (const StringField& field : kStrings) {
    const NodeView node = root.at_path(field.path);
    if (const auto value = optionalString(ctx, node, field.path)) {
      field.set(config, *value);
    }
  }

  const NodeView extrinsics = root.at_path("extrinsics.T_imu_lidar");
  const Eigen::Vector3d translation = requiredVector3(ctx, extrinsics["translation"], "extrinsics.T_imu_lidar.translation");
  const Eigen::Quaterniond rotation = requiredQuaternionXyzw(ctx, extrinsics["rotation_xyzw"], "extrinsics.T_imu_lidar.rotation_xyzw");
  config.extrinsics.T_imu_lidar = Isometry3d::Identity();
  config.extrinsics.T_imu_lidar.linear() = rotation.toRotationMatrix();
  config.extrinsics.T_imu_lidar.translation() = translation;
}

void validateSchema(const Config& config) {
  for (const NumberField& field : kNumbers) {
    applyNumberRule(field, field.get(config));
  }
  for (const IntField& field : kInts) {
    if (field.rule == IntRule::Positive && field.get(config) <= 0) {
      throw std::invalid_argument(std::string(field.path) + " must be positive");
    }
  }
  for (const StringField& field : kStrings) {
    if (field.choices == nullptr || isAllowedChoice(field.get(config), field.choices)) {
      continue;
    }
    if (field.reject_message != nullptr) {
      throw std::invalid_argument(field.reject_message);
    }
    throwChoice(field.path, field.choices);
  }
}

}  // namespace

Config loadConfig(const std::filesystem::path& path) {
  toml::table root;
  try {
    root = toml::parse_file(path.string());
  } catch (const toml::parse_error& error) {
    std::ostringstream message;
    message << "failed to parse TOML config '" << path.string() << "': " << error;
    throw std::runtime_error(message.str());
  }

  Config config;
  config.output.profile_name = path.stem().string();
  ParseContext ctx;
  if (root.at_path("sensor.imu.gravity")) {
    // Profiles using the module layout default to the validated gravity-aligned
    // output and leave feedback BA off unless explicitly enabled.
    config.methodB.gravity_aligned_output = true;
    config.methodB.local_feedback_ba = false;
    config.pgo.enabled = optionalBool(ctx, root.at_path("pgo.enabled"), "pgo.enabled").value_or(true);
    if (!config.pgo.enabled) throw std::invalid_argument("pgo.enabled must be true for the mapping pipeline");
    if (optionalBool(ctx, root.at_path("pgo.occupancy.enabled"), "pgo.occupancy.enabled").value_or(false)) {
      throw std::invalid_argument("pgo.occupancy.enabled must be false: occupancy grid was removed");
    }
  } else if (!root.at_path("imu.gravity")) {
    throwMissing("sensor.imu.gravity");
  }
  loadSchema(ctx, root, config);
  rejectUnknownKeys(ctx, root);
  validateConfig(config);
  return config;
}

void requireFreshMapDirectory(const std::filesystem::path& directory) {
  if (directory.empty()) {
    throw std::invalid_argument("methodB map directory is empty");
  }
  std::error_code error;
  const bool exists = std::filesystem::exists(directory, error);
  if (error) {
    throw std::runtime_error("cannot inspect map directory: " + error.message());
  }
  if (!exists) return;
  if (!std::filesystem::is_directory(directory, error) || error) {
    throw std::runtime_error("map directory is not a directory");
  }
  std::filesystem::directory_iterator entries(directory, error);
  if (error) {
    throw std::runtime_error("cannot inspect map directory: " + error.message());
  }
  if (entries != std::filesystem::directory_iterator()) {
    throw std::runtime_error("map directory is not empty");
  }
}

void validateConfig(const Config& config) {
  validateSchema(config);

  const auto& crop = config.odometry.crop_box;
  if (!std::isfinite(crop.min_x) || !std::isfinite(crop.min_y) || !std::isfinite(crop.min_z) || !std::isfinite(crop.max_x) ||
      !std::isfinite(crop.max_y) || !std::isfinite(crop.max_z) || crop.min_x >= crop.max_x || crop.min_y >= crop.max_y || crop.min_z >= crop.max_z) {
    throw std::invalid_argument("odometry.crop_box bounds must be finite and ordered");
  }

  requireRelativeTrajectoryFile(config.output.trajectory_file);
  if (config.methodB.voxel_capacity < 2) {
    throw std::invalid_argument("odometry.voxel_capacity must be at least 2");
  }

  if (config.submap.ba.min_frames < 3) {
    throw std::invalid_argument("submap.ba.min_frames must be at least 3");
  }
  const auto& loop = config.pgo.loop_closure;
  if (loop.local_departure_radius_m < loop.local_search_radius_m) {
    throw std::invalid_argument("pgo.loop_closure.local_departure_radius_m must be >= local_search_radius_m");
  }
  if (loop.global_search_radius_max_m < loop.global_search_radius_min_m) {
    throw std::invalid_argument("pgo.loop_closure.global_search_radius_max_m must be >= global_search_radius_min_m");
  }
  if (loop.global_refine_updates < 0) {
    throw std::invalid_argument("pgo.loop_closure.global_refine_updates must be nonnegative");
  }

  const Isometry3d& extrinsic = config.extrinsics.T_imu_lidar;
  if (!extrinsic.matrix().allFinite()) {
    throw std::invalid_argument("extrinsics.T_imu_lidar must contain only finite values");
  }
  const Eigen::Matrix3d should_be_identity = extrinsic.rotation().transpose() * extrinsic.rotation();
  if (!should_be_identity.isApprox(Eigen::Matrix3d::Identity(), 1e-9) || std::abs(extrinsic.rotation().determinant() - 1.0) > 1e-9) {
    throw std::invalid_argument("extrinsics.T_imu_lidar rotation must be a proper rotation");
  }
}

std::filesystem::path trajectoryOutputPath(const Config& config) {
  if (config.output.trajectory_dir.empty()) {
    return {};
  }
  return std::filesystem::path(config.output.trajectory_dir) / config.output.trajectory_file;
}

}  // namespace sapphire
