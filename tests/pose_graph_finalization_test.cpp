#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <sapphire/backend/archive.hpp>
#include <sapphire/backend/pose_graph.hpp>
#include <sapphire/backend/submap.hpp>
#include <sapphire/backend/voxelmap.hpp>

namespace sapphire {
struct PoseGraphBackendTestAccess {
  static void correct(PoseGraphBackend& backend, const Isometry3d& transform, double stamp, const Eigen::Vector3d& gravity) {
    backend.setLiveCorrection(transform, stamp, gravity);
  }
};
}  // namespace sapphire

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
                               ("sapphire-pose-graph-finalization-" +
                                std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  ~TemporaryDirectory() {
    std::error_code error;
    std::filesystem::remove_all(path, error);
  }
};

sapphire::Config mappingConfig(const std::filesystem::path& directory) {
  sapphire::Config config;
  config.methodB.map_directory = directory.string();
  return config;
}

sapphire::InertialFrame frameAt(double stamp, double x) {
  sapphire::InertialFrame frame;
  frame.frame.stamp = stamp;
  frame.frame.odom = sapphire::Isometry3d::Identity();
  frame.frame.odom.translation().x() = x;
  frame.frame.cloud = std::make_shared<sapphire::PointCloud>();
  return frame;
}

sapphire::OdomFrameSample sampleAt(double stamp, double x) {
  sapphire::OdomFrameSample sample;
  sample.stamp = stamp;
  sample.T_odom_lidar = sapphire::Isometry3d::Identity();
  sample.T_odom_lidar.translation().x() = x;
  sample.converged = true;
  return sample;
}

void testQueuedFramesDrainAndSeal() {
  TemporaryDirectory directory;
  auto backend = std::make_unique<sapphire::PoseGraphBackend>(mappingConfig(directory.path));
  expect(backend->addInertialFrame(frameAt(1.0, 0.0)), "the first mapping frame is queued");
  expect(backend->addInertialFrame(frameAt(2.0, 1.0)), "the second mapping frame is queued");
  backend->recordOdometrySample(sampleAt(1.0, 0.0));
  backend->recordOdometrySample(sampleAt(1.5, 0.5));

  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  const auto open_stats = backend->stats();
  expect(open_stats.keyframes == 2, "both frames stay queued before finish");
  expect(open_stats.dropped_frames == 0, "the queue accepts both frames");
  expect(open_stats.optimized_poses == 0, "the open submap stays unsealed before finish");
  expect(backend->snapshot().optimized_poses.empty(), "no snapshot is built before it is requested");
  expect(backend->latestGlobalMap() == nullptr, "no global map is built before it is requested");
  const auto live = backend->mapTrajectory();
  expect(live.samples.size() == 2, "mapTrajectory stays readable while the worker is running");

  backend->finish();
  const auto sealed = backend->stats();
  expect(sealed.keyframes == 2, "finish keeps the queued frame count");
  expect(sealed.optimized_poses == 2, "finish drains the queue and seals both frames");
  const auto snapshot = backend->snapshot();
  expect(snapshot.optimized_poses.size() == 2, "finish requests the final snapshot before stop");
  expect(snapshot.stats.optimized_poses == sealed.optimized_poses, "the final snapshot reports the sealed poses");
  expect(backend->latestGlobalMap() != nullptr, "finish requests the final global map before stop");

  const auto trajectory = backend->mapTrajectory();
  expect(trajectory.samples.size() == 2, "the final trajectory is readable after finish returns");
  expect(trajectory.samples[0].stamp < trajectory.samples[1].stamp, "the final trajectory stamps increase");
  expect(trajectory.samples[0].T_map_lidar.matrix().allFinite() && trajectory.samples[1].T_map_lidar.matrix().allFinite(),
         "the final trajectory poses are finite");

  backend->finish();
  expect(backend->mapTrajectory().samples.size() == 2, "a second finish leaves the trajectory readable");
}

void testConfiguredSubmapWindowAndLoopSwitch() {
  TemporaryDirectory directory;
  sapphire::Archive archive(directory.path);
  auto config = mappingConfig(directory.path);
  config.submap.min_frames = 4;
  config.pgo.loop_closure.enabled = false;
  sapphire::Submap submap(archive, config.methodB, config.submap, config.pgo);
  for (int i = 0; i < 11; ++i) {
    const bool ready = submap.update(frameAt(i + 1., i * 0.5));
    expect(ready == (i == 4 || i == 8), "the configured frame count triggers sealing");
    if (ready) submap.seal();
  }
  submap.seal();
  expect(submap.snapshot().optimized_poses.size() == 11, "the configured window retains every frame pose");
  const auto session = std::filesystem::directory_iterator(directory.path)->path();
  expect(std::filesystem::is_empty(session / "places"), "disabling loop closure skips place indexing");
}

void testIllConditionedOdometryChain() {
  TemporaryDirectory directory;
  sapphire::Archive archive(directory.path);
  sapphire::Submap submap(archive, mappingConfig(directory.path).methodB);

  // The long lever arms and rotating tangent produce weak pivots even
  // though the initial prior and odometry edges constrain every pose.
  constexpr int count = 81;
  const Eigen::Vector3d stride(250., 7.5, 22.5);
  const auto axis = Eigen::Vector3d(1., 2., 3.).normalized().eval();
  for (int i = 0; i < count; ++i) {
    auto frame = frameAt(i + 1., 0.);
    frame.frame.odom.translate(i * stride);
    frame.frame.odom.rotate(Eigen::AngleAxisd(.01 * i, axis));
    if (submap.update(std::move(frame))) submap.seal();
  }
  submap.seal();
  const auto snapshot = submap.snapshot();
  expect(snapshot.stats.solver_poses == count, "the graph retains every pose in the ill-conditioned chain");
  expect(snapshot.optimized_poses.size() == count, "all poses are available after solving the chain");
  for (int i = 0; i < count; ++i) {
    const auto& pose = snapshot.optimized_poses[i];
    const Eigen::Matrix3d rotation = Eigen::AngleAxisd(.01 * i, axis).toRotationMatrix();
    expect(pose.matrix().allFinite() && (pose.translation() - i * stride).norm() < 1e-6 && pose.linear().isApprox(rotation, 1e-9),
           "QR preserves the measured step transforms without adding constraints");
  }
}

void testMapGravityUsesAnchoredGraphFrame() {
  TemporaryDirectory directory;
  auto config = mappingConfig(directory.path);
  config.methodB.gravity_aligned_output = true;
  sapphire::PoseGraphBackend backend(config);

  const Eigen::Vector3d gravity(0.3, -0.1, -9.8);
  auto initial_graph_from_odom = sapphire::Isometry3d::Identity();
  initial_graph_from_odom.rotate(Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitY()));
  sapphire::PoseGraphBackendTestAccess::correct(backend, initial_graph_from_odom, 1., gravity);
  const auto map_from_graph = backend.T_map_odom() * initial_graph_from_odom.inverse();
  const auto aligned_gravity = (backend.T_map_odom().linear() * gravity).normalized().eval();
  expect(aligned_gravity.isApprox(-Eigen::Vector3d::UnitZ(), 1e-12), "the first gravity estimate defines map vertical");

  auto graph_from_odom = sapphire::Isometry3d::Identity();
  graph_from_odom.rotate(Eigen::AngleAxisd(0.12, Eigen::Vector3d::UnitX()));
  graph_from_odom.translation() = Eigen::Vector3d(0.1, 0.3, -0.2);
  sapphire::PoseGraphBackendTestAccess::correct(backend, graph_from_odom, 2., gravity);
  const auto corrected = map_from_graph * graph_from_odom;
  expect(backend.T_map_odom().isApprox(corrected, 1e-12), "a revisit alone does not rotate map vertical");

  const Eigen::Vector3d new_gravity(-0.4, 0.2, -9.8);
  sapphire::PoseGraphBackendTestAccess::correct(backend, graph_from_odom, 3., new_gravity);
  const auto expected_gravity = (gravity + (1. - std::exp(-1.)) * (new_gravity - gravity)).normalized().eval();
  const auto new_map_from_graph = backend.T_map_odom() * graph_from_odom.inverse();
  const auto new_vertical = (new_map_from_graph.linear() * initial_graph_from_odom.linear() * expected_gravity).eval();
  expect(new_vertical.isApprox(-Eigen::Vector3d::UnitZ(), 1e-12), "the anchored map still follows gravity convergence");
}

void testWorkerExceptionReachesCaller() {
  TemporaryDirectory directory;
  auto backend = std::make_unique<sapphire::PoseGraphBackend>(mappingConfig(directory.path));
  expect(backend->addInertialFrame(frameAt(std::numeric_limits<double>::quiet_NaN(), 0.0)),
         "an invalid frame is still queued for the worker");

  bool first = false;
  try {
    backend->finish();
  } catch (const std::runtime_error& error) {
    first = std::string(error.what()).find("invalid or unordered mapping frame") != std::string::npos;
  }
  expect(first, "finish rethrows the worker exception");

  bool second = false;
  try {
    backend->finish();
  } catch (const std::runtime_error& error) {
    second = std::string(error.what()).find("invalid or unordered mapping frame") != std::string::npos;
  }
  expect(second, "a later finish rethrows the same worker exception");
}

}  // namespace

int main() {
  testQueuedFramesDrainAndSeal();
  testConfiguredSubmapWindowAndLoopSwitch();
  testIllConditionedOdometryChain();
  testMapGravityUsesAnchoredGraphFrame();
  testWorkerExceptionReachesCaller();
  std::cout << "All pose graph finalization tests passed\n";
  return EXIT_SUCCESS;
}
