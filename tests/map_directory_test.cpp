#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <regex>
#include <sapphire/backend/archive.hpp>
#include <sapphire/common/config.hpp>
#include <sapphire/system/pipeline.hpp>
#include <stdexcept>
#include <string>
#include <vector>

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

std::vector<std::filesystem::path> sessions(const std::filesystem::path& parent, const std::string& profile) {
  const std::regex pattern("[0-9]{8}-[0-9]{6}_" + profile + "(-[0-9]+)?");
  std::vector<std::filesystem::path> result;
  for (const auto& entry : std::filesystem::directory_iterator(parent)) {
    if (!entry.is_directory()) continue;
    expect(std::regex_match(entry.path().filename().string(), pattern), "map session uses the timestamp and profile name");
    expect(std::filesystem::is_directory(entry.path() / "blocks"), "session contains blocks/");
    expect(std::filesystem::is_directory(entry.path() / "places"), "session contains places/");
    result.push_back(entry.path());
  }
  return result;
}

void testDefaultDirectoryIsTheSystemTemporaryRoot() {
  TemporaryDirectory parent;
  std::filesystem::create_directory(parent.path);
  const char* old_temp = std::getenv("TMPDIR");
  const auto previous = old_temp ? std::optional<std::string>{old_temp} : std::nullopt;
  expect(::setenv("TMPDIR", parent.path.c_str(), 1) == 0, "set test temporary directory");
  {
    sapphire::Pipeline first(mappingConfig({}));
    sapphire::Pipeline second(mappingConfig({}));
    expect(sessions(parent.path, "sapphire").size() == 2, "two runs use separate directories under TMPDIR");
    first.finishMapping();
    second.finishMapping();
  }
  expect(sessions(parent.path, "sapphire").size() == 2, "the archives remain after shutdown");
  const int restored = previous ? ::setenv("TMPDIR", previous->c_str(), 1) : ::unsetenv("TMPDIR");
  expect(restored == 0, "restore TMPDIR");
}

void testConfiguredRootAndProfile() {
  TemporaryDirectory directory;
  std::filesystem::create_directory(directory.path);
  const auto root = directory.path / "maps";
  const auto profile = directory.path / "nclt.toml";
  std::ofstream(profile) << "[sensor.imu]\ngravity = 9.8\n"
                           "[extrinsics.T_imu_lidar]\ntranslation = [0, 0, 0]\nrotation_xyzw = [0, 0, 0, 1]\n"
                           "[io]\nmap_directory = " << std::quoted(root.string()) << '\n';
  auto config = sapphire::loadConfig(profile);
  config.methodB.map_directory.clear();  // Matches the empty default in the ROS wrappers.
  {
    sapphire::Pipeline first(config);
    first.finishMapping();
  }
  expect(sessions(root, "nclt").size() == 1, "TOML supplies the root and the profile name");

  const auto override_root = directory.path / "override";
  config.methodB.map_directory = override_root.string();
  sapphire::Pipeline second(config);
  expect(sessions(override_root, "nclt").size() == 1, "a nonempty caller path overrides the TOML root");
  expect(sessions(root, "nclt").size() == 1, "the override leaves the configured root intact");
}

void testNonEmptyDirectoryPreservesExistingFiles() {
  TemporaryDirectory directory;
  std::filesystem::create_directory(directory.path);
  std::ofstream(directory.path / "note.txt") << "keep";
  sapphire::Pipeline pipeline(mappingConfig(directory.path));
  expect(sessions(directory.path, "sapphire").size() == 1, "a nonempty root can host a new session");
  expect(!std::filesystem::exists(directory.path / "blocks"), "archive files stay inside the run directory");
  expect(std::filesystem::exists(directory.path / "note.txt"), "the existing file is preserved");
}

void testSecondArchiveKeepsTheFirstBlock() {
  TemporaryDirectory directory;
  sapphire::GaussianVoxelMap map;
  sapphire::Moments points;
  for (std::size_t frame = 0; frame < 2; ++frame) {
    for (int x = 0; x < 3; ++x) {
      for (int y = 0; y < 3; ++y) points.add(Eigen::Vector3f(.25f * x, .25f * y, .1f), frame);
    }
  }
  const auto plane = points.fit();
  expect(plane && map.insert({0, 0, 0}, *plane), "construct a writable map block");

  {
    sapphire::Archive first(directory.path, "nclt");
    map.version = 1;
    first.write(0, map);
  }
  const auto first_run = sessions(directory.path, "nclt");
  expect(first_run.size() == 1, "the first run gets a session directory");
  const auto first_path = first_run.front();
  {
    sapphire::Archive second(directory.path, "nclt");
    map.version = 2;
    second.write(0, map);
  }
  const auto runs = sessions(directory.path, "nclt");
  expect(runs.size() == 2, "the second run gets another session directory");
  const auto second_path = runs.front() == first_path ? runs.back() : runs.front();
  std::ifstream first_block(first_path / "blocks" / "0.gauss", std::ios::binary);
  std::ifstream second_block(second_path / "blocks" / "0.gauss", std::ios::binary);
  expect(sapphire::GaussianVoxelMap::read(first_block)->version == 1, "the first block survives a second run");
  expect(sapphire::GaussianVoxelMap::read(second_block)->version == 2, "the second run writes its own block");
}

void testConcurrentPipelinesUseDifferentArchives() {
  TemporaryDirectory directory;
  const auto config = mappingConfig(directory.path);
  const auto launch = [&] { return std::make_unique<sapphire::Pipeline>(config); };
  auto launch_first = std::async(std::launch::async, launch);
  auto launch_second = std::async(std::launch::async, launch);
  const auto first = launch_first.get();
  const auto second = launch_second.get();
  expect(sessions(directory.path, "sapphire").size() == 2, "concurrent starts allocate separate sessions");
}

void testFilePathIsRejected() {
  TemporaryDirectory directory;
  std::ofstream(directory.path) << "keep";
  bool rejected = false;
  try {
    sapphire::Pipeline pipeline(mappingConfig(directory.path));
  } catch (const std::filesystem::filesystem_error&) {
    rejected = true;
  }
  expect(rejected && std::filesystem::is_regular_file(directory.path), "a file is not usable as an archive directory");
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
  sapphire::Pipeline pipeline(mappingConfig(directory.path));
  expect(threadCount() > before, "the mapping worker starts without pgo.enabled");
  expect(sessions(directory.path, "sapphire").size() == 1, "mapping creates a session in the caller-supplied root");
}

}  // namespace

int main() {
  testDefaultDirectoryIsTheSystemTemporaryRoot();
  testConfiguredRootAndProfile();
  testNonEmptyDirectoryPreservesExistingFiles();
  testSecondArchiveKeepsTheFirstBlock();
  testConcurrentPipelinesUseDifferentArchives();
  testFilePathIsRejected();
  testWorkerStartsWithoutPgoEnabled();
  std::cout << "All map directory tests passed\n";
  return EXIT_SUCCESS;
}
