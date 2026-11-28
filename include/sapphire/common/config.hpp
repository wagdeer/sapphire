#pragma once

#include <filesystem>
#include <sapphire/common/cloud_ingest.hpp>
#include <sapphire/common/types.hpp>

namespace sapphire {

/// Load and validate a Sapphire TOML configuration file.
/// Throws std::runtime_error when the file cannot be parsed, a required field
/// is missing, a kept field has the wrong type, or a key is neither kept, an
/// original-frontend key still present in the root profiles, nor a retired
/// `[pgo.occupancy]` key. Retired occupancy keys are ignored and not stored.
/// Other unknown keys are still rejected.
/// Throws std::invalid_argument when a value fails validation.
/// `methodB.map_directory` is not read. The caller sets
/// `Config::MethodB::map_directory` after this returns.
Config loadConfig(const std::filesystem::path& path);

/// The map directory must be missing or an empty directory.
/// Throws std::invalid_argument when `directory` is empty.
/// Throws std::runtime_error when it exists and is not an empty directory.
void requireFreshMapDirectory(const std::filesystem::path& directory);

/// Validate a fully constructed configuration.
/// Throws std::invalid_argument when a value is invalid.
void validateConfig(const Config& config);

/// Join output.trajectory_dir and output.trajectory_file.
/// Empty when the dump is disabled.
std::filesystem::path trajectoryOutputPath(const Config& config);

/// Copy the schema lidar time fields into the runtime lock. This is the only
/// place those fields are transferred; ROS wrappers do not copy them again.
inline sensor::LidarTimeSession makeLidarTimeSession(const Config::Sensor::Lidar& lidar) {
  sensor::IngestConfig ingest;
  ingest.time_field = lidar.time_field;
  ingest.time_unit = lidar.time_unit;
  ingest.time_ref = lidar.time_ref;
  ingest.max_scan_duration = lidar.max_scan_duration;
  ingest.header_tolerance = lidar.header_tolerance;
  return sensor::LidarTimeSession(ingest);
}

}  // namespace sapphire
