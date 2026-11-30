#include <chrono>
#include <filesystem>
#include <sapphire/system/pipeline.hpp>
#include <stdexcept>
#include <vector>

namespace {

struct TemporaryMap {
  std::filesystem::path path = std::filesystem::temp_directory_path() /
                               ("sapphire-pipeline-imu-test-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  ~TemporaryMap() {
    std::error_code error;
    std::filesystem::remove_all(path, error);
  }
};

sapphire::PointCloudConstPtr scan(double end) {
  auto points = std::make_shared<sapphire::PointCloud>();
  for (int axis = 0; axis < 3; ++axis) {
    for (int i = 0; i < 8; ++i) {
      for (int j = 0; j < 8; ++j) {
        sapphire::Point p{};
        auto xyz = p.getVector3fMap();
        xyz[axis] = 4.f;
        xyz[(axis + 1) % 3] = i * .5f;
        xyz[(axis + 2) % 3] = j * .5f;
        p.data[3] = 1.f;
        p.timestamp = end - .001 * (7 - j);
        points->push_back(p);
      }
    }
  }
  return points;
}

}  // namespace

int main() {
  TemporaryMap map;
  sapphire::Config config;
  config.pgo.enabled = true;
  config.methodB.enabled = true;
  config.methodB.map_directory = map.path.string();
  config.imu.init.gravity_mag = 9.8;
  auto& extrinsics = config.extrinsics.T_imu_lidar;
  extrinsics.translation() << .112, .176, -.247;
  extrinsics.linear() = Eigen::AngleAxisd(.63, Eigen::Vector3d::UnitX()).toRotationMatrix();
  const Eigen::Vector3d bias(.01, -.02, .03);
  sapphire::Pipeline pipeline(config);
  std::size_t tracked = 0;
  int imu_index = 0;
  double last_imu = 0.;
  for (int i = 0; i < 24; ++i) {
    const double end = .095 + .1 * i;
    while (last_imu < end) {
      last_imu = .003 + .01 * imu_index++;
      pipeline.pushImu({last_imu, {0., 0., 9.8}, bias});
    }
    pipeline.pushLidar(scan(end));
    const auto pose = pipeline.latestResult();
    if (!pose.converged) continue;
    ++tracked;
    if (pose.stamp != end || !pose.T_world_lidar.matrix().allFinite()) {
      throw std::runtime_error("LiDAR state must be at the scan end");
    }
    const auto propagated = pipeline.latestPropagatedResult();
    if (!propagated || propagated->stamp != last_imu) {
      throw std::runtime_error("the raw IMU sample after the scan must still reach the IMU-rate state");
    }
  }
  if (tracked < 10) throw std::runtime_error("pipeline failed to start tracking");

  // Spin about the stationary IMU. A nonzero angular acceleration separates
  // the endpoint gyro used for velocity from the integration interval average.
  constexpr double dt = .01;
  const Eigen::Vector3d omega(0., 0., 2.);
  const Eigen::Vector3d alpha(0., 0., 3.);
  const auto rest = pipeline.latestPropagatedResult().value();
  std::vector<sapphire::OdometryResult> spin;
  for (int i = 0; i < 10; ++i) {
    last_imu += dt;
    pipeline.pushImu({last_imu, {0., 0., 9.8}, bias + omega + (i * dt) * alpha});
    spin.push_back(pipeline.latestPropagatedResult().value());
  }

  const auto& center = spin[6];
  const auto before = spin[5].T_world_lidar.translation();
  const auto after = spin[7].T_world_lidar.translation();
  const Eigen::Vector3d velocity = (after - before) / (2 * dt);
  const Eigen::Vector3d acceleration = (after + before - 2. * center.T_world_lidar.translation()) / (dt * dt);
  const Eigen::Matrix3d R = center.T_world_lidar.linear() * extrinsics.linear().transpose();
  const Eigen::Vector3d rate = omega + .06 * alpha;
  const auto& r = extrinsics.translation();
  const Eigen::Vector3d expected_acceleration = R * (alpha.cross(r) + rate.cross(rate.cross(r)));
  if ((center.v_world - velocity).norm() > .001 || (acceleration - expected_acceleration).norm() > .002) {
    throw std::runtime_error("IMU-rate LiDAR output must follow the rotated lever arm");
  }

  // End the scan between IMU samples to exercise the interpolated gyro.
  const double scan_end = last_imu - .5 * dt;
  const double spin_time = .085;
  auto end_from_imu = spin[8].T_world_lidar * extrinsics.inverse();
  const double step = .5 * dt;
  const double delta_yaw = (omega.z() + .08 * alpha.z()) * step + .5 * alpha.z() * step * step;
  end_from_imu.rotate(Eigen::AngleAxisd(delta_yaw, Eigen::Vector3d::UnitZ()));
  spin.back().T_world_lidar = end_from_imu * extrinsics;
  spin.back().stamp = scan_end;
  auto rotating_scan = std::make_shared<sapphire::PointCloud>(*scan(scan_end));
  for (std::size_t i = 0; i < rotating_scan->size(); ++i) {
    auto& point = rotating_scan->points[i];
    const auto& beam = spin[i % spin.size()];
    const Eigen::Vector3d world = rest.T_world_lidar * point.getVector3fMap().cast<double>();
    point.getVector3fMap() = (beam.T_world_lidar.inverse() * world).cast<float>();
    point.timestamp = beam.stamp;
  }
  pipeline.pushLidar(rotating_scan);
  const auto result = pipeline.latestResult();
  const Eigen::Matrix3d end_rotation = result.T_world_lidar.linear() * extrinsics.linear().transpose();
  const Eigen::Vector3d expected_velocity = end_rotation * (omega + spin_time * alpha).cross(r);
  if (result.stamp != scan_end || (result.v_world - expected_velocity).norm() > .001) {
    throw std::runtime_error("scan-end output must use the instantaneous LiDAR-origin velocity");
  }
  pipeline.finishMapping();
  const auto trajectory = pipeline.mapTrajectory();
  if (trajectory.samples.empty() || trajectory.samples.back().stamp != result.stamp) {
    throw std::runtime_error("trajectory must include the spinning scan");
  }
  const auto& mapped = trajectory.samples.back();
  const Eigen::Matrix3d map_from_world = mapped.T_map_lidar.linear() * result.T_world_lidar.linear().transpose();
  if ((mapped.v_map - map_from_world * result.v_world).norm() > 1.e-10) {
    throw std::runtime_error("trajectory must preserve the LiDAR velocity in its map frame");
  }
}
