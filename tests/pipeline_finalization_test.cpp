#include <chrono>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

#include <sapphire/odometry/pipeline.hpp>

namespace {

[[noreturn]] void fail(const std::string& message) {
  std::cerr << "FAILED: " << message << '\n';
  std::exit(EXIT_FAILURE);
}

void expect(bool condition, const std::string& message) {
  if (!condition) fail(message);
}

struct TemporaryDirectory {
  std::filesystem::path path = std::filesystem::temp_directory_path() /
                               ("sapphire-pipeline-finalization-" +
                                std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  ~TemporaryDirectory() {
    std::error_code error;
    std::filesystem::remove_all(path, error);
  }
};

sapphire::PointCloudConstPtr scan(double end) {
  auto points = std::make_shared<sapphire::PointCloud>();
  for (int axis = 0; axis < 3; ++axis) {
    for (int i = 0; i < 8; ++i) {
      for (int j = 0; j < 8; ++j) {
        sapphire::Point point{};
        auto xyz = point.getVector3fMap();
        xyz[axis] = 4.f;
        xyz[(axis + 1) % 3] = i * .5f;
        xyz[(axis + 2) % 3] = j * .5f;
        point.data[3] = 1.f;
        point.timestamp = end - .001 * (7 - j);
        points->push_back(point);
      }
    }
  }
  return points;
}

void testFinishMappingSealsAndCanRepeat() {
  TemporaryDirectory directory;
  sapphire::Config config;
  config.methodB.map_directory = directory.path.string();
  config.imu.init.gravity_mag = 9.8;
  sapphire::OdometryPipeline pipeline(config);

  int imu_index = 0;
  double last_imu = 0.;
  bool live_trajectory = false;
  for (int i = 0; i < 40 && pipeline.keyframeCount() < 2; ++i) {
    const double end = .095 + .1 * i;
    while (last_imu < end) {
      last_imu = .003 + .01 * imu_index++;
      pipeline.pushImu({last_imu, {0., 0., 9.8}, Eigen::Vector3d::Zero()});
    }
    pipeline.pushLidar(scan(end));
    if (!pipeline.mapTrajectory().samples.empty()) live_trajectory = true;
  }
  expect(live_trajectory, "mapTrajectory stays readable during the run");
  expect(pipeline.keyframeCount() >= 2, "the run queues more than one mapping frame");
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  expect(pipeline.poseGraphSnapshot().stats.optimized_poses == 0, "fewer than a full submap stays open before finishMapping");
  expect(pipeline.latestPoseGraphMap() == nullptr, "the final map is not exported before finishMapping");

  pipeline.finishMapping();
  const auto snapshot = pipeline.poseGraphSnapshot();
  expect(snapshot.stats.keyframes == pipeline.keyframeCount(), "finishMapping drains every queued frame");
  expect(snapshot.stats.optimized_poses == snapshot.stats.keyframes, "finishMapping seals the open submap");
  expect(snapshot.optimized_poses.size() == snapshot.stats.keyframes, "the final snapshot is readable after finishMapping returns");
  expect(pipeline.latestPoseGraphMap() != nullptr, "the final global map is readable after finishMapping returns");

  const auto trajectory = pipeline.mapTrajectory();
  expect(trajectory.samples.size() >= 2, "the final trajectory is readable after finishMapping returns");
  for (std::size_t i = 0; i < trajectory.samples.size(); ++i) {
    expect(trajectory.samples[i].T_map_lidar.matrix().allFinite(), "a final trajectory pose is finite");
    if (i > 0) {
      expect(trajectory.samples[i].stamp > trajectory.samples[i - 1].stamp, "the final trajectory stamps increase");
    }
  }

  pipeline.finishMapping();
  expect(pipeline.mapTrajectory().samples.size() == trajectory.samples.size(), "a second finishMapping leaves the trajectory readable");
}

}  // namespace

int main() {
  testFinishMappingSealsAndCanRepeat();
  std::cout << "All pipeline finalization tests passed\n";
  return EXIT_SUCCESS;
}
