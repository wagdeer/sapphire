#pragma once

#include <Eigen/Core>
#include <chrono>
#include <memory>
#include <optional>
#include <sapphire/backend/pose_graph.hpp>
#include <sapphire/odometry/imu_init.hpp>
#include <sapphire/types.hpp>

namespace sapphire {

class Pipeline2;

/// OdometryPipeline — public LiDAR-inertial odometry API.
///
/// The body is the existing Pipeline2. Scan time comes from point timestamps.
/// Zero ROS dependency, pure C++17 + Eigen.
class OdometryPipeline {
 public:
  explicit OdometryPipeline(const Config& config);
  ~OdometryPipeline();

  /// Whether initialization has completed.
  bool initialized() const;

  /// Access the initialization result (valid after initialized()).
  /// Throws std::logic_error if called before initialization completes.
  const ImuInitializer::Result& imuInitResult() const;

  /// Wall-clock budget for a scan to wait until buffered IMU covers its
  /// newest point time. Sensor time does not extend this wait.
  static constexpr std::chrono::milliseconds kImuCoverageWait{500};

  /// Feed one LiDAR scan. The scan time comes from point timestamps.
  ///
  /// Returns immediately, leaving latestResult() unchanged, when `points`
  /// is null or empty, or when buffered IMU does not cover the newest
  /// finite point time within kImuCoverageWait. The IMU mutex is released
  /// while waiting, so pushImu() on another thread can satisfy the wait.
  /// A single-threaded caller must push IMU through that scan end before
  /// calling pushLidar().
  void pushLidar(const PointCloudConstPtr& points);

  /// Feed raw IMU. Buffering a sample wakes a pushLidar() waiting for coverage.
  void pushImu(const ImuData& imu);

  /// Retrieve the most recent LiDAR result in the map frame. When PGO is
  /// disabled, map and odom are identical.
  OdometryResult latestResult() const;

  /// Retrieve the IMU-rate state propagated from the latest LiDAR correction.
  /// Empty until the first LiDAR target has initialized the propagation base.
  std::optional<OdometryResult> latestPropagatedResult() const;

  /// Current total IMU biases.
  Eigen::Vector3d accelBias() const;
  Eigen::Vector3d gyroBias() const;

  /// Retrieve the most recent deskewed point cloud in the world frame.
  PointCloudConstPtr latestDeskewed() const;

  /// Submap diagnostics, primarily useful for deterministic verification.
  size_t keyframeCount() const;
  size_t submapTargetRevision() const;
  /// Lidar-rate trajectory in the map frame. Empty when pose-graph
  /// optimization is disabled. History follows each sample's keyframe.
  MapTrajectory mapTrajectory() const { return pgo_backend_.mapTrajectory(); }

  /// Finish the open submap before exporting the final map or trajectory.
  void finishMapping() { pgo_backend_.finish(); }

  PoseGraphSnapshot poseGraphSnapshot() const { return pgo_backend_.snapshot(); }
  void requestPoseGraphSnapshot() { pgo_backend_.requestSnapshot(); }
  void requestPoseGraphMap() { pgo_backend_.requestGlobalMap(); }
  PointCloudConstPtr latestPoseGraphMap() const { return pgo_backend_.latestGlobalMap(); }
  void requestOccupancyGrid() { pgo_backend_.requestOccupancyGrid(); }
  std::shared_ptr<const OccupancyGridMsg> latestOccupancyGrid() const { return pgo_backend_.latestOccupancyGrid(); }

 private:
  PoseGraphBackend pgo_backend_;
  std::unique_ptr<Pipeline2> pipeline2_;
};

}  // namespace sapphire
