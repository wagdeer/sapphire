#include "ankerl/unordered_dense.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {

struct Int3 {
  int x = 0;
  int y = 0;
  int z = 0;
  bool operator==(const Int3& other) const { return x == other.x && y == other.y && z == other.z; }
};

// Same mixing as VoxelKeyHash. Deliberately not marked is_avalanching, so a
// container that re-mixes weak hashes still does that work.
struct Int3Hash {
  std::size_t operator()(const Int3& v) const noexcept {
    return static_cast<std::uint64_t>(v.x) * 73856093u ^ static_cast<std::uint64_t>(v.y) * 19349663u ^
           static_cast<std::uint64_t>(v.z) * 83492791u;
  }
};

template <class T, class = void>
struct has_avalanching : std::false_type {};

template <class T>
struct has_avalanching<T, std::void_t<typename T::is_avalanching>> : std::true_type {};

static_assert(!has_avalanching<Int3Hash>::value, "Int3Hash must not claim is_avalanching");

struct Stats {
  std::uint64_t checksum = 0;
  std::uint64_t operations = 0;
};

void mix(std::uint64_t& checksum, std::uint64_t value) { checksum = checksum * 0x9E3779B185EBCA87ull + value + 1ull; }

[[noreturn]] void fail(const std::string& message) { throw std::runtime_error(message); }

std::string key_text(const Int3& key) {
  return "(" + std::to_string(key.x) + "," + std::to_string(key.y) + "," + std::to_string(key.z) + ")";
}

constexpr int kAxis = 20;
constexpr int kSpacing = 4;
constexpr int kSparse = kAxis * kAxis * kAxis;
constexpr int kCapacity = 20000;
constexpr int kFill = kCapacity - kSparse;
constexpr int kChurn = 4000;
constexpr int kPackedRounds = 20;
constexpr int kRepeats = 11;

static_assert(kSparse == 8000, "sparse batch size drifted");
static_assert(kFill > 0 && kChurn > 0 && kChurn < kSparse, "int3 workload no longer fits the capacity script");

Int3 sparse_key(int n) {
  const int x = n % kAxis;
  const int y = (n / kAxis) % kAxis;
  const int z = n / (kAxis * kAxis);
  return {x * kSpacing, y * kSpacing, z * kSpacing};
}

Int3 fill_key(int i) { return {i, 1, -1}; }

Int3 churn_key(int i) { return {i, 3, -2}; }

// VoxelSampler packs a voxel index, shifted by (1000, 1000, 1000), as
// z in the top bits, then y, then x. Fifteen bits each is enough here.
std::size_t pack_voxel_sampler_key(int x, int y, int z) {
  constexpr int offset = 1000;
  const auto ix = static_cast<std::size_t>(x + offset);
  const auto iy = static_cast<std::size_t>(y + offset);
  const auto iz = static_cast<std::size_t>(z + offset);
  return (iz << 30) | (iy << 15) | ix;
}

const std::vector<std::size_t>& packed_keys() {
  static const std::vector<std::size_t> keys = [] {
    std::vector<std::size_t> out;
    for (int z = 0; z < 5; ++z) {
      for (int y = 0; y < 20; ++y) {
        for (int x = 0; x < 20; ++x) out.push_back(pack_voxel_sampler_key(x, y, z));
      }
    }
    const std::size_t unique = out.size();
    for (std::size_t i = 0; i < 500; ++i) out.push_back(out[(i * 7) % unique]);
    return out;
  }();
  return keys;
}

template <class Map, bool Check>
Stats run_int3(const char* container) {
  using Model = std::unordered_map<Int3, std::uint32_t, Int3Hash>;
  Map map;
  [[maybe_unused]] std::conditional_t<Check, Model, char> model{};
  Stats stats;

  auto insert_new = [&](const Int3& key, std::uint32_t value) {
    const auto result = map.try_emplace(key, value);
    ++stats.operations;
    mix(stats.checksum, result.second ? static_cast<std::uint64_t>(value) + 1ull : 0ull);
    if (!result.second || result.first->second != value) {
      fail(std::string(container) + " int3 insert failed for " + key_text(key));
    }
    if constexpr (Check) {
      const auto stored = model.try_emplace(key, value);
      if (!stored.second || stored.first->second != value) {
        fail(std::string(container) + " int3 model rejected " + key_text(key));
      }
    }
  };

  auto find_key = [&](const Int3& key) {
    const auto found = map.find(key);
    ++stats.operations;
    const bool hit = found != map.end();
    mix(stats.checksum, hit ? static_cast<std::uint64_t>(found->second) + 1ull : 0ull);
    if constexpr (Check) {
      const auto expected = model.find(key);
      const bool expect_hit = expected != model.end();
      if (hit != expect_hit) {
        fail(std::string(container) + " int3 find " + (hit ? "hit" : "missed") + " " + key_text(key) +
             " but the model " + (expect_hit ? "has it" : "does not"));
      }
      if (hit && found->second != expected->second) {
        fail(std::string(container) + " int3 find value mismatch at " + key_text(key) + ": stored " +
             std::to_string(found->second) + ", model " + std::to_string(expected->second));
      }
    }
  };

  auto erase_key = [&](const Int3& key) {
    const auto removed = map.erase(key);
    ++stats.operations;
    mix(stats.checksum, removed);
    if constexpr (Check) {
      const auto expected = model.erase(key);
      if (removed != expected) {
        fail(std::string(container) + " int3 erase of " + key_text(key) + " removed " + std::to_string(removed) +
             " entries, model removed " + std::to_string(expected));
      }
    }
  };

  for (int n = 0; n < kSparse; ++n) insert_new(sparse_key(n), static_cast<std::uint32_t>(n));

  for (int n = 0; n < kSparse; ++n) {
    const Int3 key = sparse_key(n);
    for (int x = -1; x <= 1; ++x) {
      for (int y = -1; y <= 1; ++y) {
        for (int z = -1; z <= 1; ++z) find_key(Int3{key.x + x, key.y + y, key.z + z});
      }
    }
  }

  for (int i = 0; i < kFill; ++i) insert_new(fill_key(i), static_cast<std::uint32_t>(kSparse + i));
  if constexpr (Check) {
    if (map.size() != static_cast<std::size_t>(kCapacity) || model.size() != map.size()) {
      fail(std::string(container) + " int3 size is " + std::to_string(map.size()) + " at the capacity limit, expected " +
           std::to_string(kCapacity));
    }
  }

  // Once the map is at the limit, every further insert is paired with one erase.
  for (int i = 0; i < kChurn; ++i) {
    const Int3 added = churn_key(i);
    const Int3 dropped = sparse_key(i);
    find_key(added);
    insert_new(added, static_cast<std::uint32_t>(kCapacity + i));
    find_key(added);
    erase_key(dropped);
    find_key(dropped);
  }
  return stats;
}

template <class Map, bool Check>
Stats run_packed(const char* container) {
  using Model = std::unordered_map<std::size_t, std::size_t>;
  Map map;
  [[maybe_unused]] std::conditional_t<Check, Model, char> model{};
  Stats stats;
  const auto& keys = packed_keys();

  for (int round = 0; round < kPackedRounds; ++round) {
    map.reserve(10000);
    ++stats.operations;
    if constexpr (Check) model.reserve(keys.size());

    std::size_t index = 0;
    for (const std::size_t key : keys) {
      const auto found = map.find(key);
      ++stats.operations;
      if (found == map.end()) {
        mix(stats.checksum, 0ull);
        const auto placed = map.emplace(key, index);
        ++stats.operations;
        mix(stats.checksum, placed.second ? index + 1ull : 0ull);
        if (!placed.second || placed.first->second != index) {
          fail(std::string(container) + " packed emplace failed for key " + std::to_string(key));
        }
        if constexpr (Check) {
          const auto stored = model.emplace(key, index);
          if (!stored.second || stored.first->second != index) {
            fail(std::string(container) + " packed model rejected key " + std::to_string(key));
          }
        }
        ++index;
      } else {
        mix(stats.checksum, found->second + 1ull);
        if constexpr (Check) {
          const auto expected = model.find(key);
          if (expected == model.end() || expected->second != found->second) {
            fail(std::string(container) + " packed find value mismatch at key " + std::to_string(key));
          }
        }
      }
    }

    map.clear();
    ++stats.operations;
    mix(stats.checksum, 7ull);
    if constexpr (Check) {
      model.clear();
      if (map.size() != 0) fail(std::string(container) + " packed clear left " + std::to_string(map.size()) + " entries");
    }
  }
  return stats;
}

std::uint64_t median(std::array<std::uint64_t, kRepeats> samples) {
  std::sort(samples.begin(), samples.end());
  return samples[samples.size() / 2];
}

template <class CheckFn, class TimeFn>
void bench(const char* container, const char* workload, CheckFn check, TimeFn time_once) {
  const Stats verified = check();
  std::array<std::uint64_t, kRepeats> samples{};
  for (auto& sample : samples) {
    const auto start = std::chrono::steady_clock::now();
    const Stats stats = time_once();
    sample = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - start).count());
    if (stats.checksum != verified.checksum || stats.operations != verified.operations) {
      fail(std::string(container) + " " + workload + " disagreed with its checked run");
    }
  }
  const std::uint64_t median_ns = median(samples);
  const double ns_per_op = static_cast<double>(median_ns) / static_cast<double>(verified.operations);
  std::cout << "container=" << container << " workload=" << workload << " ops=" << verified.operations
            << " median_ns=" << median_ns << " ns_per_op=" << ns_per_op << '\n';
}

template <class Int3Map, class PackedMap>
void bench_container(const char* container) {
  bench(
      container, "int3_neighborhood", [&] { return run_int3<Int3Map, true>(container); },
      [&] { return run_int3<Int3Map, false>(container); });
  bench(
      container, "packed_size_t", [&] { return run_packed<PackedMap, true>(container); },
      [&] { return run_packed<PackedMap, false>(container); });
}

using DenseInt3 = ankerl::unordered_dense::map<Int3, std::uint32_t, Int3Hash>;
using DensePacked = ankerl::unordered_dense::map<std::size_t, std::size_t>;

}  // namespace

int main() {
  std::cout.setf(std::ios::fixed);
  std::cout.precision(2);
  std::cout << "compiler=" << __VERSION__ << '\n';
  std::cout << "repeats=" << kRepeats << '\n';

  bench_container<DenseInt3, DensePacked>("ankerl::unordered_dense::map");
}
