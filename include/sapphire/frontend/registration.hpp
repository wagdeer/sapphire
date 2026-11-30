#pragma once

#include <deque>
#include <optional>
#include <sapphire/frontend/ieskf.hpp>
#include <sapphire/frontend/localmap.hpp>
#include <sapphire/common/voxel_filter.hpp>

#include "ankerl/unordered_dense.h"

namespace sapphire {

class RevisitExchange;
class LocalPlaneExchange;
struct RevisitTarget;
struct GaussianVoxelMap;

struct MeasureGroup {
  LidarData lidar;
  std::deque<FilterImuSample> imu;
  FilterImuSample end_imu;
};

class Registration {
 public:
  Registration(const Config& config, RevisitExchange& exchange, LocalPlaneExchange& local_planes);
  bool process(MeasureGroup scan);
  void rememberKeyframe(double stamp, const Isometry3d& pose);
  const Isometry3d& globalFromOdom() const { return global_from_odom_; }
  std::size_t revisitVersion() const { return version_; }
  bool initialized() const { return state_ != &Registration::initializeFilter; }
  const iEskf& filter() const { return filter_; }
  PointCloudConstPtr deskewed() const { return deskewed_; }
  std::size_t matches() const { return matches_; }
  double accelerationStd() const { return accel_scale_ * std::sqrt(accel_variation_ / imu_count_); }
  float accelerationScale() const { return accel_scale_; }

 private:
  friend struct RegistrationTestAccess;

  struct VerificationScan {
    double stamp;
    Isometry3d prediction;
    std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>> points;
  };

  struct Keyframe {
    double stamp;
    Isometry3d odom_pose;
    std::optional<VerificationScan> next_scan;
  };

  const GaussianVoxelMap* updateRevisit(double stamp, const Isometry3d& odom,
                                         const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& scan);
  void verifyRevisit(const RevisitTarget& target, double stamp, const Keyframe& anchor);

  RevisitExchange& exchange_;
  LocalPlaneExchange& local_planes_;
  std::deque<Keyframe> keyframes_;
  const RevisitTarget* active_ = nullptr;
  std::size_t attempted_ = 0, version_ = 0;
  Eigen::Isometry3d global_from_odom_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3f target_from_odom_ = Eigen::Isometry3f::Identity();

  class VoxelSampler {
   public:
    explicit VoxelSampler(float leaf_size);
    void filter(const PointCloud& input, PointCloud& output);

   private:
    float voxel_size_;
    float inv_voxel_size_;
    ankerl::unordered_dense::map<std::size_t, std::size_t> voxel_map_;
    std::vector<Point, Eigen::aligned_allocator<Point>> points_;
    std::vector<float> dist2_;
    const Eigen::Vector3i offset_ = Eigen::Vector3i(1000, 1000, 1000);
  };

  bool initializeFilter();
  bool initializeMap();
  bool track();
  void deskew();
  void observe();
  void insertScan();

  struct Plane {
    std::array<double, 4> coefficients;
    Eigen::Vector3d center;
    Eigen::Matrix<double, 2, 3> angular_error;
    double center_variance;

    double weight(const Eigen::Vector3f& point) const;
  };
  static bool fitPlane(int count, const std::array<Eigen::Vector3f, 5>& points, Plane& plane);

  using KNNHeapType = KNNHeap<5, Eigen::Vector3f>;
  using State = bool (Registration::*)();
  State state_ = &Registration::initializeFilter;
  iEskf filter_;
  LocalMap<Eigen::Vector3f, float> map_;
  VoxelSampler sampler_;
  FilterPose lidar_to_imu_;
  MeasureGroup measures_;
  double gravity_;
  ImuConfig::Noise imu_noise_;
  int imu_count_ = 0;
  double accel_variation_ = 0.;
  Eigen::Vector3f mean_gyro_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f mean_accel_ = Eigen::Vector3f::Zero();
  float accel_scale_ = 1.f;
  FilterPose initial_pose_;
  int initial_scans_ = 0;
  PointCloudPtr deskewed_ = std::make_shared<PointCloud>();
  PointCloudPtr sampled_ = std::make_shared<PointCloud>();
  std::vector<DynamicState> imu_states_;
  std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>> world_points_, scan_points_;
  std::vector<Plane> planes_;
  std::vector<int> match_indices_;
  std::vector<float> point_ranges_;
  std::vector<std::uint8_t> plane_mask_, neighbor_mask_;
  std::size_t matches_ = 0;
  std::size_t search_count_ = 0;
};

}  // namespace sapphire
