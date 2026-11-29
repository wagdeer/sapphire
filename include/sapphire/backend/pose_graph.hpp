#pragma once

#include <cstddef>
#include <memory>
#include <sapphire/common/types.hpp>
#include <vector>

namespace sapphire {

class RevisitExchange;
class LocalPlaneExchange;
struct InertialFrame;

struct PoseGraphStats {
  size_t keyframes = 0;
  size_t optimized_poses = 0;
  size_t loop_candidates = 0;
  size_t loop_registration_failures = 0;
  size_t loop_edges = 0;
  double correction_translation = 0.0;
  double correction_rotation = 0.0;
  size_t revision = 0;
  size_t dropped_frames = 0;
  size_t solver_poses = 0;
  size_t solver_factors = 0;
  size_t glc_summaries = 0;
  double isam_odometry_ms = 0.;
};

/// Loop endpoints for visualization. `source` is the query keyframe and
/// `target` is the historical keyframe. The factor itself runs the other
/// way, so its noise stays in the registration tangent.
struct PoseGraphEdge {
  size_t source = 0;
  size_t target = 0;
};

struct PoseGraphSnapshot {
  PoseGraphStats stats;
  std::vector<Isometry3d> optimized_poses;
  std::vector<PoseGraphEdge> loop_edges;
};

/// Asynchronous ROS-free pose-graph and loop-closure backend.
///
/// The frontend remains entirely in the odom frame. The live pose uses the
/// latest keyframe's rigid map-from-odom correction. Historical lidar poses
/// are replayed from the keyframe that owned each stamp.
class PoseGraphBackend {
 public:
  explicit PoseGraphBackend(const Config& config);
  ~PoseGraphBackend();

  PoseGraphBackend(const PoseGraphBackend&) = delete;
  PoseGraphBackend& operator=(const PoseGraphBackend&) = delete;

  /// Queue one mapping frame for the backend worker. Returns false when the
  /// worker has already failed or stopped, or when the frame queue is full.
  bool addInertialFrame(InertialFrame frame);

  /// After the last sensor callback, seal the open submap and join the worker.
  /// Requests the final snapshot and global map before the worker is stopped.
  /// A successful return can be repeated. A worker exception is rethrown on
  /// every later call, including the destructor, which logs it.
  void finish();

  /// Remember an accepted lidar pose in the odom frame. Replay anchors the
  /// sample to the keyframe whose stamp owns it. IMU propagation is not recorded.
  void recordOdometrySample(const OdomFrameSample& odom_frame_sample);

  /// Replay recorded samples with each owning keyframe's optimized pose.
  /// A sample whose keyframe is not optimized yet uses T_map_odom(), which
  /// is the same formula with the latest optimized keyframe.
  MapTrajectory mapTrajectory() const;

  /// Thread-safe snapshot of the latest optimized map-from-odom transform.
  Isometry3d T_map_odom() const;

  PoseGraphStats stats() const;

  /// Latest completed visualization snapshot. Pose arrays remain empty
  /// until requestSnapshot() has been serviced by the backend worker.
  PoseGraphSnapshot snapshot() const;

  /// Request optimized poses and loop edges on the backend worker.
  void requestSnapshot();

  /// Request a sparse global map rebuild on the backend worker.
  void requestGlobalMap();

  /// Latest completed sparse map. Empty until one has been requested.
  PointCloudConstPtr latestGlobalMap() const;

 private:
  friend class Pipeline;
  friend struct PoseGraphBackendTestAccess;
  void setLiveCorrection(const Isometry3d& transform, double stamp, const Eigen::Vector3d& gravity_odom);
  RevisitExchange& revisitExchange();
  LocalPlaneExchange& localPlanes();

  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace sapphire
