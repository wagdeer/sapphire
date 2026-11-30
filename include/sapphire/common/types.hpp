#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#define PCL_NO_PRECOMPILE
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace sapphire {

// ═══════════════════════════════════════════════════════════════════
//  Point Types
// ═══════════════════════════════════════════════════════════════════

/// Unified LiDAR point type for all sensors.
///
/// ROS wrapper maps sensor-specific fields (Livox 'offset_time', Velodyne 'time',
/// Ouster 't', etc.) into this canonical type. Downstream algorithms only see this.
struct EIGEN_ALIGN16 Point {
  PCL_ADD_POINT4D;  // x, y, z as floats, data[3]=1
  float intensity;
  double timestamp;  // absolute seconds, same clock as ImuData.stamp

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

using PointCloud = pcl::PointCloud<Point>;
using PointCloudPtr = PointCloud::Ptr;
using PointCloudConstPtr = PointCloud::ConstPtr;

// ═══════════════════════════════════════════════════════════════════
//  Math Types
// ═══════════════════════════════════════════════════════════════════

using Vector3d = Eigen::Vector3d;
using Isometry3f = Eigen::Isometry3f;
using Isometry3d = Eigen::Isometry3d;

// ═══════════════════════════════════════════════════════════════════
//  Sensor Data
// ═══════════════════════════════════════════════════════════════════

/// Raw IMU measurement (single sample)
struct ImuData {
  double stamp = 0.0;     // seconds
  Eigen::Vector3d accel;  // m/s^2, in IMU frame
  Eigen::Vector3d gyro;   // rad/s, in IMU frame

  bool isFinite() const { return std::isfinite(stamp) && accel.allFinite() && gyro.allFinite(); }
};

/// IMU navigation state at a specific timestamp.
struct NavigationState {
  double stamp = 0.0;
  Isometry3d T_world_imu = Isometry3d::Identity();
  Eigen::Vector3d v_world = Eigen::Vector3d::Zero();
  bool valid = false;
};

/// Map-frame pose returned by latestResult() / latestPropagatedResult().
/// The stored frontend sample is an OdomFrameSample and is not premultiplied
/// by T_map_odom.
struct OdometryResult {
  Isometry3d T_world_lidar;  // T_map_odom * T_odom_lidar
  Eigen::Vector3d v_world = Eigen::Vector3d::Zero();  // LiDAR origin, expressed in the map frame.
  double stamp = 0.0;
  bool converged = false;
};

/// Accepted lidar sample in the odometry frame. Map correction stays in the
/// publishers above; recording this into the pose graph must not apply it.
struct OdomFrameSample {
  Isometry3d T_odom_lidar = Isometry3d::Identity();
  Eigen::Vector3d v_odom = Eigen::Vector3d::Zero();  // LiDAR origin, expressed in the odom frame.
  double stamp = 0.0;
  bool converged = false;
};

/// One odom-frame lidar pose anchored to the keyframe that owned it.
/// After a graph update the map pose is
/// `T_map_i * T_odom_i^{-1} * T_odom`, not the latest rigid correction.
struct MapTrajectorySample {
  double stamp = 0.0;
  /// Index into the keyframe sequence. Samples between keyframes keep
  /// the previous keyframe, so their relative odometry shape is unchanged.
  size_t keyframe = 0;
  Isometry3d T_map_lidar = Isometry3d::Identity();
  Eigen::Vector3d v_map = Eigen::Vector3d::Zero();  // LiDAR origin, expressed in the map frame.
};

/// Full replay of recorded lidar poses. `revision` matches PoseGraphStats
/// and advances only when optimized keyframe poses are published.
struct MapTrajectory {
  size_t revision = 0;
  std::vector<MapTrajectorySample> samples;
};

// ═══════════════════════════════════════════════════════════════════
//  Configuration
// ═══════════════════════════════════════════════════════════════════

/// Gravity magnitude stored from the TOML `imu.gravity` key.
/// Method B estimates the accelerometer scale from this value.
struct ImuInitConfig {
  double gravity_mag = 9.80665;  // m/s²
};

/// GICP registration parameters.
/// Defaults match the validated DLIO Mid-360 profile.
struct RegistrationConfig {
  int max_iterations = 32;
  double transformation_epsilon = 0.01;  // m
  double rotation_epsilon = 0.01;        // rad
  double max_correspondence_dist = 0.5;  // m
  int k_correspondences = 16;
  /// Drop a scan after crop and preprocess when fewer points remain.
  int min_preprocessed_points = 64;
  /// Drop a scan after voxel downsampling when the registration source is smaller.
  int min_source_points = 64;
  /// Reject Registration::align when GICP or VGICP inliers are below this count.
  /// Loop closure uses pgo.lidar_min_inliers instead.
  int min_inliers = 64;
  /// Sensor displacement of C * T_prior, in meters. Not ||C.translation()||:
  /// a yaw about the sensor far from the origin puts the lever arm there.
  double max_correction_trans = 1.0;
  double max_correction_rot_deg = 20.0;  // deg — reject if larger
};

/// Initialization and process noise of the odometry filter.
struct ImuConfig {
  ImuInitConfig init;
  struct Noise {
    double gyro_var = 0.01;
    double accel_var = 0.01;
    double gyro_bias_var = 0.0001;
    double accel_bias_var = 0.0001;
  } noise;
};

/// Top-level configuration — will be loaded from TOML
struct Config {
  struct Extrinsics {
    /// Maps LiDAR-frame points into the IMU frame.
    Isometry3d T_imu_lidar = Isometry3d::Identity();
  } extrinsics;

  struct Odometry {
    /// Leaf size used to downsample each deskewed scan.
    double voxel_size = 0.25;
    /// Axis-aligned box in LiDAR frame; points inside are removed (robot body).
    struct CropBox {
      double min_x = -1.0;
      double min_y = -1.0;
      double min_z = -1.0;
      double max_x = 1.0;
      double max_y = 1.0;
      double max_z = 1.0;

      bool contains(const Point& point) const {
        return point.x >= min_x && point.x <= max_x && point.y >= min_y && point.y <= max_y && point.z >= min_z && point.z <= max_z;
      }
    } crop_box;
  } odometry;

  struct Submap {
    int min_voxel_num = 72;
    int min_frames = 20;
    double max_deformation_m = 0.10;
    struct Ba {
      int min_frames = 8;
      int min_planes = 16;
      int max_iterations = 3;
      double relative_cost_tolerance = 1e-6;
    } ba;
  } submap;

  struct Pgo {
    /// A module profile requires the mapping backend to be enabled.
    /// The legacy profile switch is ignored.
    bool enabled = false;
    double keyframe_distance = 0.5;
    double keyframe_rotation = 0.3;
    double loop_min_time_separation = 30.0;
    double loop_min_travel_distance = 30.0;
    double loop_max_rotation = 3.14;
    /// Radius for spatial loop candidates. Up to five historical frames
    /// inside this radius are tried, nearest first; that count is fixed
    /// in the backend, not a toml field.
    double loop_search_radius = 30.0;
    int loop_search_stride = 2;
    int target_frame_count = 50;
    double source_voxel_size = 0.4;
    double target_voxel_size = 0.4;
    /// Odometry travel around the query whose keyframe clouds are
    /// transformed into the query frame before GICP. The graph node
    /// spacing stays keyframe_distance. Zero keeps the query scan alone.
    double source_travel_radius_m = 10.0;
    /// Drop a point farther than this from the scan that observed it.
    /// The gate is in that scan's body frame, before the odometry
    /// transform into the query. NodeBuilder uses the same 20 m.
    double source_max_range_m = 20.0;
    /// Cap on the query window. A stationary spin never leaves the
    /// travel radius, so the frame count would otherwise grow without
    /// bound. Same limit as NodeBuilder::max_history_frames.
    int source_max_frames = 256;
    /// GICP loop acceptance. Point covariances use 20 neighbors.
    /// Translation and rotation convergence epsilons stay 0.01 in code.
    int lidar_min_inliers = 64;
    int lidar_max_iterations = 32;
    double lidar_max_correspondence_m = 2.0;
    double lidar_min_overlap = 0.5;
    double lidar_max_fitness_m2 = 0.5;
    /// Diagonal floors added to the GICP covariance before it is
    /// inverted into the loop factor. Hessian order is GTSAM Pose3:
    /// rotation first, translation second.
    double lidar_translation_sigma_m = 0.2;
    double lidar_rotation_sigma_rad = 0.1;
    /// Drop a loop trial when any binary edge, after optimization on an
    /// ISAM2 copy, exceeds this multiple of that edge's standard
    /// deviation. Translation uses the largest absolute component;
    /// rotation uses the geodesic angle. Intern name:
    /// pose_graph.max_constraint_error_sigma.
    double max_constraint_error_sigma = 3.0;
    double update_period_sec = 1.0;
    int map_frame_stride = 3;
    double map_voxel_size = 0.8;
    double relinearize_threshold = 0.1;
    int relinearize_skip = 10;
    struct LoopClosure {
      bool enabled = true;
      double local_search_radius_m = 18.0;
      double local_departure_radius_m = 22.0;
      int local_max_candidates = 3;
      double local_min_overlap = 0.45;
      double global_search_radius_min_m = 20.0;
      double global_search_radius_max_m = 90.0;
      double global_search_radius_growth = 0.014;
      double global_departure_radius_m = 25.0;
      int global_max_candidates = 15;
      double fft_min_score = 0.10;
      double fft_min_ambiguity = 1.18;
      double global_min_overlap = 0.53;
      double global_max_rms_m = 0.085;
      int global_refine_updates = 8;
    } loop_closure;
  } pgo;

  struct MethodB {
    /// Not a pipeline switch. loadConfig does not read it.
    bool enabled = false;
    /// Optional caller override for io.map_directory.
    std::string map_directory;
    int voxel_capacity = 350000;
    double max_range_m = 0.0;  // Zero disables the optional frontend far-range cutoff.
    double map_range_m = 30.0;  // Per-keyframe range for sealed mapping geometry.
    bool local_feedback = false;  // Use recent planes in scan matching.
    bool local_feedback_ba = true;  // Adjust the recent poses before fitting feedback planes.
    bool gravity_aligned_output = false;  // Use the estimated gravity for the public map's vertical axis.
  } methodB;

  ImuConfig imu;

  /// Optional LiDAR time classification. Omitted TOML keys stay automatic.
  /// time_field, time_unit, time_ref, max_scan_duration, and header_tolerance
  /// and require_point_time match sensor::DecodeConfig.
  struct Sensor {
    struct Lidar {
      std::string time_field = "auto";
      std::string time_unit = "auto";
      std::string time_ref = "auto";
      double max_scan_duration = 0.5;
      double header_tolerance = 0.5;
      bool require_point_time = true;
    } lidar;
  } sensor;

  struct Output {
    /// Optional TUM dump. trajectory_file is relative to trajectory_dir.
    std::string trajectory_dir;
    std::string trajectory_file = "trajectory.tum";
    /// Map session root. Empty uses the system temporary directory.
    std::string map_directory;
    /// Set by loadConfig from the TOML filename stem.
    std::string profile_name;
  } output;
};

}  // namespace sapphire

// Register PCL point type so pcl::fromROSMsg / toROSMsg work automatically
// and small_gicp can consume it directly.
POINT_CLOUD_REGISTER_POINT_STRUCT(sapphire::Point, (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(double, timestamp, timestamp))
