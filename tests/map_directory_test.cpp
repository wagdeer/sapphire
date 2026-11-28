#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sapphire/odometry/pipeline.hpp>
#include <stdexcept>
#include <string>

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
                               ("sapphire-map-directory-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  ~TemporaryDirectory() {
    std::error_code error;
    std::filesystem::remove_all(path, error);
  }
};

sapphire::Config mappingConfig(const std::filesystem::path& directory) {
  sapphire::Config config;
  config.pgo.enabled = false;
  config.methodB.enabled = false;
  config.methodB.map_directory = directory.string();
  return config;
}

void testEmptyDirectoryIsRejected() {
  sapphire::Config config;
  config.methodB.map_directory.clear();
  bool threw = false;
  try {
    sapphire::OdometryPipeline pipeline(config);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  expect(threw, "an empty map directory is rejected before mapping starts");
}

void testNonEmptyDirectoryWithoutBlocksIsRejected() {
  TemporaryDirectory directory;
  std::filesystem::create_directories(directory.path);
  std::ofstream(directory.path / "note.txt") << "keep";
  bool threw = false;
  try {
    sapphire::OdometryPipeline pipeline(mappingConfig(directory.path));
  } catch (const std::runtime_error& error) {
    threw = true;
    expect(std::string(error.what()).find("not empty") != std::string::npos, "the rejection names a non-empty directory");
  }
  expect(threw, "a non-empty directory without blocks/ is rejected");
  expect(!std::filesystem::exists(directory.path / "blocks"), "rejection does not create blocks/");
  expect(std::filesystem::exists(directory.path / "note.txt"), "rejection leaves the existing file");
}

void testSecondPipelineCannotReuseTheDirectory() {
  TemporaryDirectory directory;
  sapphire::OdometryPipeline first(mappingConfig(directory.path));
  expect(std::filesystem::is_directory(directory.path / "blocks"), "the first pipeline creates blocks/");
  expect(std::filesystem::is_directory(directory.path / "places"), "the first pipeline creates places/");
  bool threw = false;
  try {
    sapphire::OdometryPipeline second(mappingConfig(directory.path));
  } catch (const std::runtime_error&) {
    threw = true;
  }
  expect(threw, "a second pipeline rejects the directory the first one owns");
}

int threadCount() {
  int count = 0;
  for (const auto& entry : std::filesystem::directory_iterator("/proc/self/task")) {
    (void)entry;
    ++count;
  }
  return count;
}

void testWorkerStartsWithoutPgoEnabled() {
  TemporaryDirectory directory;
  const int before = threadCount();
  sapphire::OdometryPipeline pipeline(mappingConfig(directory.path));
  expect(threadCount() > before, "the mapping worker starts without pgo.enabled");
  expect(std::filesystem::is_directory(directory.path / "blocks"), "mapping starts in the caller-supplied directory");
}

}  // namespace

int main() {
  testEmptyDirectoryIsRejected();
  testNonEmptyDirectoryWithoutBlocksIsRejected();
  testSecondPipelineCannotReuseTheDirectory();
  testWorkerStartsWithoutPgoEnabled();
  std::cout << "All map directory tests passed\n";
  return EXIT_SUCCESS;
}
