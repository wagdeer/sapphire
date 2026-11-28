#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

namespace {

[[noreturn]] void fail(const std::string& message) {
  std::cerr << "FAILED: " << message << '\n';
  std::exit(EXIT_FAILURE);
}

void expect(bool condition, const std::string& message) {
  if (!condition) {
    fail(message);
  }
}

std::string readFile(const std::string& path) {
  std::ifstream input(path);
  if (!input) {
    fail("unable to read " + path);
  }
  std::ostringstream buffer;
  buffer << input.rdbuf();
  return buffer.str();
}

size_t nextFunction(const std::string& source, size_t from) {
  const char* markers[] = {"\nvoid SapphireRos::", "\nbool SapphireRos::"};
  size_t next = std::string::npos;
  for (const char* marker : markers) {
    const size_t found = source.find(marker, from);
    if (found < next) {
      next = found;
    }
  }
  return next;
}

std::string functionBody(const std::string& source, const std::string& signature, const std::string& path) {
  const size_t start = source.find(signature);
  if (start == std::string::npos) {
    fail(path + " is missing " + signature);
  }
  const size_t end = nextFunction(source, start + signature.size());
  if (end == std::string::npos) {
    return source.substr(start);
  }
  return source.substr(start, end - start);
}

void requireOrder(const std::string& body, const std::string& earlier, const std::string& later, const std::string& where) {
  const size_t first = body.find(earlier);
  const size_t second = body.find(later);
  if (first == std::string::npos) {
    fail(where + " is missing " + earlier);
  }
  if (second == std::string::npos) {
    fail(where + " is missing " + later);
  }
  if (first >= second) {
    fail(where + " writes or reads out of order: " + earlier + " must precede " + later);
  }
}

void requireEmptyIsFailure(const std::string& body, const std::string& where) {
  const size_t empty_at = body.find("TrajectorySaveStatus::Empty");
  if (empty_at == std::string::npos) {
    fail(where + " does not handle TrajectorySaveStatus::Empty");
  }
  const size_t next_case = body.find("case ", empty_at + 1);
  const std::string empty_case = body.substr(empty_at, next_case == std::string::npos ? std::string::npos : next_case - empty_at);
  expect(empty_case.find("return false") != std::string::npos, where + " must treat an empty trajectory as failure");
  expect(empty_case.find("return true") == std::string::npos, where + " must not treat an empty trajectory as success");
}

void requireShutdownOrder(const std::string& source, const std::string& path) {
  expect(source.find("finalizeMapping") == std::string::npos, path + " must keep the name finishMapping()");
  const std::string save = functionBody(source, "bool SapphireRos::saveTrajectory()", path);
  requireOrder(save, "stopAcceptingSensorData();", "pipeline_->finishMapping();", path);
  requireOrder(save, "pipeline_->finishMapping();", "pipeline_->poseGraphSnapshot()", path);
  requireOrder(save, "pipeline_->poseGraphSnapshot()", "pipeline_->latestPoseGraphMap()", path);
  requireOrder(save, "pipeline_->latestPoseGraphMap()", "pipeline_->mapTrajectory()", path);
  requireOrder(save, "pipeline_->mapTrajectory()", "publishFinalOutputs(", path);
  requireOrder(save, "publishFinalOutputs(", "sapphire::saveMapTrajectory(", path);
  expect(save.find("sapphire::saveMapTrajectory(") != std::string::npos, path + " must write the TUM file");
  requireEmptyIsFailure(save, path);

  const std::string lidar_signature =
      source.find("void SapphireRos::lidarCallback(") != std::string::npos ? "void SapphireRos::lidarCallback(" : "void SapphireRos::lidar_callback(";
  const std::string imu_signature =
      source.find("void SapphireRos::imuCallback(") != std::string::npos ? "void SapphireRos::imuCallback(" : "void SapphireRos::imu_callback(";
  const std::string lidar = functionBody(source, lidar_signature, path);
  const std::string imu = functionBody(source, imu_signature, path);
  requireOrder(lidar, "sensor_input_stopped_", "pipeline_->pushLidar(", path + " lidar callback");
  requireOrder(imu, "sensor_input_stopped_", "pipeline_->pushImu(", path + " imu callback");
}

void requireLaunchHasMapDirectory(const std::string& path, const std::string& required) {
  const std::string text = readFile(path);
  expect(text.find(required) != std::string::npos, path + " must pass map_directory");
}

}  // namespace

int main() {
  const std::string src = SAPPHIRE_WORKSPACE_SRC;

  requireLaunchHasMapDirectory(src + "/sapphire_ros1/launch/sapphire.launch", "<param name=\"map_directory\"");
  requireLaunchHasMapDirectory(src + "/sapphire_ros1/launch/hilti_2022_handheld.launch", "<arg name=\"map_directory\" value=\"$(arg map_directory)\"/>");
  requireLaunchHasMapDirectory(src + "/sapphire_ros2/launch/sapphire.launch.py", "LaunchConfiguration('map_directory')");

  const std::string ros1 = readFile(src + "/sapphire_ros1/src/sapphire_ros.cpp");
  const std::string ros2 = readFile(src + "/sapphire_ros2/src/sapphire_ros.cpp");
  expect(ros1.find("param<std::string>(\"map_directory\"") != std::string::npos, "ROS 1 must read map_directory");
  expect(ros2.find("declare_parameter<std::string>(\"map_directory\"") != std::string::npos, "ROS 2 must read map_directory");
  requireShutdownOrder(ros1, "sapphire_ros1/src/sapphire_ros.cpp");
  requireShutdownOrder(ros2, "sapphire_ros2/src/sapphire_ros.cpp");

  const std::string ros1_main = readFile(src + "/sapphire_ros1/src/main.cpp");
  const std::string ros2_main = readFile(src + "/sapphire_ros2/src/main.cpp");
  requireOrder(ros1_main, "spinner.stop();", "saveTrajectory()", "sapphire_ros1/src/main.cpp");
  requireOrder(ros2_main, "executor.spin();", "saveTrajectory()", "sapphire_ros2/src/main.cpp");
  expect(ros1_main.find("saveMapTrajectory") == std::string::npos, "ROS 1 main must not write TUM itself");
  expect(ros2_main.find("saveMapTrajectory") == std::string::npos, "ROS 2 main must not write TUM itself");

  std::cout << "wrapper contract passed\n";
  return EXIT_SUCCESS;
}
