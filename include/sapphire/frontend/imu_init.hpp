#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace sapphire {

/// Result shape returned by OdometryPipeline::imuInitResult().
/// The frontend fills it from the filter after initializeFilter.
/// Method B does not construct an ImuInitializer.
class ImuInitializer {
 public:
  struct Result {
    Eigen::Vector3d gyro_bias;     // rad/s
    Eigen::Vector3d accel_bias;    // m/s²
    Eigen::Quaterniond q_gravity;  // IMU → world (Z = up in world frame)
    double accel_std;              // quality indicator (m/s²)
    /// Multiply a raw specific-force sample to obtain m/s².
    double accel_scale = 1.0;
  };
};

}  // namespace sapphire
