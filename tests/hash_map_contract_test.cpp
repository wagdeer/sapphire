#include <sapphire/backend/voxelmap.hpp>
#include <sapphire/frontend/localmap.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace sapphire;

void expect(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

std::string key_text(const VoxelKey& key) {
  return "(" + std::to_string(key.x) + "," + std::to_string(key.y) + "," + std::to_string(key.z) + ")";
}

FittedVoxel horizontal_plane(const Eigen::Vector3f& center, float radius) {
  FittedVoxel voxel;
  voxel.plane.center = center;
  voxel.plane.normal = Eigen::Vector3f(0.f, 0.f, 1.f);
  voxel.plane.radius = radius;
  voxel.plane.sigma = 0.05f;
  voxel.gaussian.points = 8;
  voxel.gaussian.frames = 2;
  return voxel;
}

void test_gaussian_lookup() {
  GaussianVoxelMap map;
  const struct Sample {
    VoxelKey key;
    Eigen::Vector3f point;
  } samples[] = {
      {{0, 0, 0}, {0.4f, 0.4f, 0.5f}},
      {{2, 0, 0}, {2.2f, 0.3f, 0.5f}},
      {{0, 3, -1}, {0.5f, 3.5f, -0.4f}},
      {{-4, 1, 2}, {-3.2f, 1.8f, 2.1f}},
  };

  for (const auto& sample : samples) {
    expect(key(sample.point) == sample.key, "test query " + key_text(sample.key) + " does not fall in that voxel");
    expect(map.insert(sample.key, horizontal_plane(sample.point, 0.8f)),
           "GaussianVoxelMap::insert rejected a new voxel " + key_text(sample.key));
  }
  expect(map.size() == 4, "GaussianVoxelMap::size is " + std::to_string(map.size()) + " after 4 inserts");

  for (const auto& sample : samples) {
    const VoxelPlane* hit = map.lookup(sample.point);
    expect(hit != nullptr, "GaussianVoxelMap::lookup missed inserted voxel " + key_text(sample.key));
    expect(hit->center == sample.point,
           "GaussianVoxelMap::lookup returned a different plane for voxel " + key_text(sample.key));
  }

  const Eigen::Vector3f absent(50.2f, -80.4f, 12.7f);
  expect(map.lookup(absent) == nullptr, "GaussianVoxelMap::lookup returned a plane for a point in an empty voxel");

  const auto size_before = map.size();
  expect(!map.insert(samples[0].key, horizontal_plane(samples[0].point, 0.8f)),
         "GaussianVoxelMap::insert of a duplicate voxel returned true");
  expect(map.size() == size_before, "GaussianVoxelMap::size grew from " + std::to_string(size_before) + " to " +
                                         std::to_string(map.size()) + " after a rejected duplicate insert");
}

// coarseLookup walks the 27 cells whose indices differ by at most 1 on each axis.
void test_gaussian_coarse_neighborhood() {
  GaussianVoxelMap map;
  const VoxelKey cell{10, 0, 0};
  const Eigen::Vector3f center(10.2f, 0.5f, 0.5f);
  expect(key(center) == cell, "coarse-lookup plane is not stored in its own cell");
  expect(map.insert(cell, horizontal_plane(center, 2.f)), "GaussianVoxelMap::insert rejected the coarse-lookup plane");

  const Eigen::Vector3f inside[] = {
      center,
      {9.9f, 0.5f, 0.5f},
      {11.05f, 0.5f, 0.5f},
      {10.2f, 1.4f, 0.5f},
      {10.2f, -0.4f, 0.5f},
      {11.0f, 1.2f, 0.5f},
      {9.1f, -0.3f, 0.5f},
  };
  for (const auto& query : inside) {
    const VoxelKey query_key = key(query);
    const int dx = std::abs(query_key.x - cell.x);
    const int dy = std::abs(query_key.y - cell.y);
    const int dz = std::abs(query_key.z - cell.z);
    expect(dx <= 1 && dy <= 1 && dz <= 1, "coarse-lookup query " + key_text(query_key) + " is outside the 3x3x3 window");
    const VoxelPlane* hit = map.coarseLookup(query);
    expect(hit != nullptr, "GaussianVoxelMap::coarseLookup missed a plane inside the 3x3x3 neighborhood of " +
                               key_text(query_key));
    expect(hit->center == center, "GaussianVoxelMap::coarseLookup returned a different plane for " + key_text(query_key));
  }

  // Close enough to pass the geometric gate, but two cells away, so the 27-cell window must miss it.
  const Eigen::Vector3f outside_window(8.99f, 0.5f, 0.5f);
  expect(std::abs(key(outside_window).x - cell.x) == 2,
         "outside-window query was not two cells away from the inserted plane");
  expect(map.coarseLookup(outside_window) == nullptr,
         "GaussianVoxelMap::coarseLookup returned a plane for a point outside the 3x3x3 neighborhood");
  expect(map.lookup(Eigen::Vector3f(40.2f, 0.5f, 0.5f)) == nullptr,
         "GaussianVoxelMap::lookup returned a plane for a distant point");
}

void test_gaussian_resident_bytes() {
  GaussianVoxelMap map;
  map.reserve(8);
  expect(map.insert({0, 0, 0}, horizontal_plane({0.5f, 0.5f, 0.5f}, 0.8f)),
         "GaussianVoxelMap::insert after reserve rejected the first voxel");
  const std::size_t after_first = map.residentBytes();
  std::cout << "residentBytes after reserve+insert: " << after_first << '\n';
  expect(after_first > 0, "GaussianVoxelMap::residentBytes is 0 after reserve and insert");

  for (int i = 1; i <= 40; ++i) {
    expect(map.insert({i, 2, -3}, horizontal_plane({static_cast<float>(i) + 0.5f, 2.5f, -2.5f}, 0.8f)),
           "GaussianVoxelMap::insert rejected voxel " + std::to_string(i) + " while growing past the reservation");
  }
  const std::size_t after_more = map.residentBytes();
  std::cout << "residentBytes after more inserts: " << after_more << '\n';
  expect(after_more >= after_first, "GaussianVoxelMap::residentBytes shrank from " + std::to_string(after_first) + " to " +
                                         std::to_string(after_more) + " after inserting more voxels");
}

void test_local_map() {
  using Map = LocalMap<Eigen::Vector3f, float>;
  // Production default capacity is one million. A few hundred points must not exercise eviction.
  Map map(Map::Options(0.5f, 1000000));

  constexpr int axis = 8;
  Map::Points cloud;
  std::vector<Eigen::Vector3f> placed;
  cloud.reserve(static_cast<std::size_t>(axis * axis * axis));
  placed.reserve(cloud.capacity());
  for (int x = 0; x < axis; ++x) {
    for (int y = 0; y < axis; ++y) {
      for (int z = 0; z < axis; ++z) {
        // One point per sub-voxel, so the map keeps the inserted coordinate.
        const Eigen::Vector3f point(1.125f + x * 0.25f, 2.125f + y * 0.25f, 3.125f + z * 0.25f);
        placed.push_back(point);
        cloud.push_back(point);
      }
    }
  }
  expect(placed.size() == 512, "local-map fixture did not build a few hundred points");
  map.insert(cloud);

  const Eigen::Vector3f query = placed[placed.size() / 2];
  std::vector<float> distances;
  distances.reserve(placed.size());
  for (const auto& point : placed) distances.push_back((point - query).squaredNorm());
  std::nth_element(distances.begin(), distances.begin() + 4, distances.end());
  const float fifth_nearest = distances[4];

  Map::KNNHeapType neighbors;
  map.getTopK(query, neighbors);
  expect(neighbors.count == 5, "LocalMap::getTopK returned " + std::to_string(neighbors.count) +
                                   " neighbors for an inserted point, expected 5");

  bool found_query = false;
  float nearest = std::numeric_limits<float>::infinity();
  for (std::uint8_t i = 0; i < neighbors.count; ++i) {
    nearest = std::min(nearest, neighbors.dist2_[i]);
    const Eigen::Vector3f& returned = neighbors.points_[i];
    const auto match = std::find_if(placed.begin(), placed.end(), [&](const Eigen::Vector3f& point) {
      return (point - returned).squaredNorm() < 1e-12f;
    });
    expect(match != placed.end(), "LocalMap::getTopK returned a point that was not inserted");
    if ((returned - query).squaredNorm() < 1e-12f) found_query = true;
    expect(neighbors.dist2_[i] <= fifth_nearest + 1e-5f,
           "LocalMap::getTopK returned a point farther than the fifth nearest inserted point");
  }
  expect(found_query, "LocalMap::getTopK did not return the queried point");
  expect(nearest < 1e-8f, "LocalMap::getTopK nearest distance is " + std::to_string(nearest) +
                             ", so the inserted point was not the nearest neighbor");

  Map::KNNHeapType distant;
  map.getTopK(Eigen::Vector3f(400.f, 400.f, 400.f), distant);
  expect(distant.count == 0, "LocalMap::getTopK returned " + std::to_string(distant.count) +
                                 " neighbors for a point far from the inserted cluster");
}
}  // namespace

int main() {
  test_gaussian_lookup();
  test_gaussian_coarse_neighborhood();
  test_gaussian_resident_bytes();
  test_local_map();
}
