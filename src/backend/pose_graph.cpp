#include <spdlog/spdlog.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include <sapphire/backend/pose_graph.hpp>
#include <sapphire/backend/submap.hpp>
#include <sapphire/backend/archive.hpp>

namespace sapphire {

class PoseGraphBackend::Impl {
  class SubmapState {
   public:
    explicit SubmapState(const Config& config)
        : config_(config),
          archive_(config.methodB.map_directory.empty() ? config.output.map_directory : config.methodB.map_directory,
                   config.output.profile_name),
          submap_(archive_, config.methodB, config.submap, config.pgo) {}

    bool addFrame(InertialFrame&& frame) {
      const auto tail = tail_.load(std::memory_order_relaxed);
      if (tail - head_.load(std::memory_order_acquire) == queue_.size()) {
        ++dropped_;
        return false;
      }
      queue_[tail % queue_.size()] = std::move(frame);
      tail_.store(tail + 1, std::memory_order_release);
      return true;
    }

    void record(const OdomFrameSample& sample) {
      std::lock_guard lock(samples_mutex_);
      samples_.push_back(sample);
    }

    void setCorrection(const Isometry3d& correction, double stamp, const Eigen::Vector3d& gravity_odom) {
      std::lock_guard lock(correction_mutex_);
      correction_.graph_from_odom = correction;
      if (!config_.methodB.gravity_aligned_output || !gravity_odom.allFinite() || gravity_odom.squaredNorm() < 1.e-6) return;

      constexpr double smoothing_seconds = 1.0;
      if (gravity_stamp_) {
        const double weight = -std::expm1(-std::max(0., stamp - *gravity_stamp_) / smoothing_seconds);
        gravity_ += weight * (gravity_odom - gravity_);
      } else {
        gravity_ = gravity_odom;
        graph_from_initial_odom_ = correction.linear();
      }
      gravity_stamp_ = stamp;

      // Express gravity in the anchored graph frame.
      // Revisit corrections update graph_from_odom independently.
      const Eigen::Vector3d gravity_graph = graph_from_initial_odom_ * gravity_;
      correction_.map_from_graph.linear() =
          Eigen::Quaterniond::FromTwoVectors(gravity_graph, -Eigen::Vector3d::UnitZ()).toRotationMatrix();
    }

    Isometry3d correction() const {
      const auto frames = correctionFrames();
      return frames.map_from_graph * frames.graph_from_odom;
    }

    MapTrajectory mapTrajectory() const {
      MapTrajectory trajectory;
      const auto solution = std::atomic_load(&solution_);
      const auto frames = correctionFrames();
      std::vector<OdomFrameSample> samples;
      {
        std::lock_guard lock(samples_mutex_);
        samples = samples_;
      }
      trajectory.samples.reserve(samples.size());
      if (solution) trajectory.revision = solution->stats.revision;
      std::size_t next = 0;
      for (const auto& sample : samples) {
        auto transform = frames.graph_from_odom;
        if (solution && !solution->keyframes.empty()) {
          const auto& keyframes = solution->keyframes;
          while (next + 1 < keyframes.size() && keyframes[next + 1].stamp <= sample.stamp) ++next;
          if (keyframes[next].stamp <= sample.stamp && sample.stamp <= keyframes.back().stamp) {
            transform = keyframes[next].correction;
          }
        }
        transform = frames.map_from_graph * transform;
        trajectory.samples.push_back({sample.stamp, next, transform * sample.T_odom_lidar, transform.linear() * sample.v_odom});
      }
      return trajectory;
    }

    PoseGraphStats stats() const {
      const auto solution = std::atomic_load(&solution_);
      auto result = solution ? solution->stats : PoseGraphStats{};
      result.keyframes = tail_.load(std::memory_order_acquire);
      result.dropped_frames = dropped_.load(std::memory_order_relaxed);
      const auto alignment = correction();
      result.correction_translation = alignment.translation().norm();
      result.correction_rotation = Eigen::AngleAxisd(alignment.linear()).angle();
      return result;
    }

    PoseGraphSnapshot snapshot() const {
      const auto snapshot = std::atomic_load(&snapshot_);
      auto result = snapshot ? *snapshot : PoseGraphSnapshot{};
      result.stats = stats();
      return result;
    }

    RevisitExchange& revisitExchange() { return archive_.revisitExchange(); }
    LocalPlaneExchange& localPlanes() { return submap_.localPlanes(); }
    bool requestSnapshot() { return request(Snapshot); }
    bool requestGlobalMap() { return request(Map); }
    PointCloudConstPtr latestGlobalMap() const { return std::atomic_load(&map_); }

    bool hasFrames() const { return head_.load(std::memory_order_relaxed) != tail_.load(std::memory_order_acquire); }
    bool hasRequests() const { return requests_.load(std::memory_order_acquire) != 0; }

    void processFrames() {
      auto head = head_.load(std::memory_order_relaxed);
      const auto tail = tail_.load(std::memory_order_acquire);
      while (head != tail) {
        auto& frame = queue_[head % queue_.size()];
        odom_poses_.push_back(frame.frame.odom);
        if (submap_.update(std::move(frame))) {
          submap_.seal();
          publish();
        }
        frame = {};
        head_.store(++head, std::memory_order_release);
      }
    }

    void processRequests() { processRequests(requests_.exchange(0, std::memory_order_acq_rel)); }

    void drain() {
      submap_.seal();
      publish();
      processRequests(requested_views_.load(std::memory_order_acquire));
    }

   private:
    enum Request : unsigned { Snapshot = 1, Map = 2 };

    bool request(Request request) {
      requested_views_.fetch_or(request, std::memory_order_relaxed);
      return !(requests_.fetch_or(request, std::memory_order_release) & request);
    }

    struct Keyframe {
      double stamp;
      Isometry3d correction;
    };

    struct Solution {
      PoseGraphStats stats;
      std::vector<Keyframe> keyframes;
    };

    void publish() {
      const auto optimized = submap_.optimizedFrames();
      auto solution = std::make_shared<Solution>();
      solution->stats = submap_.stats();
      solution->keyframes.reserve(optimized.size());
      for (std::size_t i = 0; i < optimized.size(); ++i) {
        const auto& [stamp, pose] = optimized[i];
        solution->keyframes.push_back({stamp, pose * odom_poses_[i].inverse()});
      }
      std::atomic_store(&solution_, std::shared_ptr<const Solution>(std::move(solution)));
    }

    void processRequests(unsigned requests) {
      if (!requests) return;
      const auto map_from_graph = correctionFrames().map_from_graph;
      if (requests & Snapshot) {
        auto snapshot = std::make_shared<PoseGraphSnapshot>(submap_.snapshot());
        for (auto& pose : snapshot->optimized_poses) pose = map_from_graph * pose * config_.extrinsics.T_imu_lidar;
        std::atomic_store(&snapshot_, std::shared_ptr<const PoseGraphSnapshot>(std::move(snapshot)));
      }
      if (requests & Map) {
        spdlog::debug("[methodB] map_export_begin");
        auto map = submap_.globalMap(config_.pgo.map_voxel_size);
        if (config_.methodB.gravity_aligned_output) {
          const auto rotation = map_from_graph.linear().cast<float>().eval();
          for (auto& point : *map) point.getVector3fMap() = (rotation * point.getVector3fMap()).eval();
        }
        std::atomic_store(&map_, PointCloudConstPtr(std::move(map)));
        spdlog::debug("[methodB] map_export_end");
      }
    }

    PointCloudConstPtr map_;
    const Config config_;
    Archive archive_;
    Submap submap_;
    std::vector<Isometry3d> odom_poses_;
    std::vector<OdomFrameSample> samples_;
    mutable std::mutex samples_mutex_, correction_mutex_;
    struct CorrectionFrames {
      Isometry3d graph_from_odom = Isometry3d::Identity();
      Isometry3d map_from_graph = Isometry3d::Identity();
    };

    CorrectionFrames correctionFrames() const {
      std::lock_guard lock(correction_mutex_);
      return correction_;
    }

    CorrectionFrames correction_;
    Eigen::Vector3d gravity_ = Eigen::Vector3d::Zero();
    std::optional<double> gravity_stamp_;
    Eigen::Matrix3d graph_from_initial_odom_ = Eigen::Matrix3d::Identity();
    std::shared_ptr<const Solution> solution_;
    std::shared_ptr<const PoseGraphSnapshot> snapshot_;
    std::array<InertialFrame, 32> queue_;
    std::atomic<std::size_t> head_{0}, tail_{0}, dropped_{0};
    std::atomic<unsigned> requests_{0}, requested_views_{0};
  };

 public:
  explicit Impl(const Config& config) {
    if (config.methodB.voxel_capacity < 2 ||
        !std::isfinite(config.methodB.max_range_m) || config.methodB.max_range_m < 0. ||
        !std::isfinite(config.methodB.map_range_m) || config.methodB.map_range_m <= 0.) {
      throw std::invalid_argument("invalid methodB configuration");
    }
    submap_state_ = std::make_unique<SubmapState>(config);
    start();
  }

  ~Impl() {
    try {
      finish();
    } catch (const std::exception& error) {
      spdlog::error("[pgo] submap processing failed: {}", error.what());
    }
  }

  void finish() {
    // requestSnapshot and requestGlobalMap return without recording once stop_
    // is set. Latch both outputs first so drain can seal, then publish them.
    if (!stop_.load(std::memory_order_acquire)) {
      requestSnapshot();
      requestGlobalMap();
    }
    {
      std::lock_guard lock(wake_mutex_);
      stop_.store(true, std::memory_order_release);
    }
    wake_cv_.notify_all();
    if (worker_.joinable()) worker_.join();
    if (submap_error_) std::rethrow_exception(submap_error_);
  }

  bool addInertialFrame(InertialFrame&& frame) {
    if (submap_failed_.load(std::memory_order_acquire)) return false;
    return wakeIf([&] { return !stop_.load(std::memory_order_acquire) && submap_state_->addFrame(std::move(frame)); });
  }

  void setLiveCorrection(const Isometry3d& correction, double stamp, const Eigen::Vector3d& gravity_odom) {
    submap_state_->setCorrection(correction, stamp, gravity_odom);
  }
  RevisitExchange& revisitExchange() { return submap_state_->revisitExchange(); }
  LocalPlaneExchange& localPlanes() { return submap_state_->localPlanes(); }

  void recordOdometrySample(const OdomFrameSample& sample) { submap_state_->record(sample); }

  MapTrajectory mapTrajectory() const { return submap_state_->mapTrajectory(); }

  Isometry3d correction() const { return submap_state_->correction(); }

  PoseGraphStats stats() const { return submap_state_->stats(); }

  PoseGraphSnapshot snapshot() const { return submap_state_->snapshot(); }

  void requestSnapshot() {
    wakeIf([&] { return !stop_.load(std::memory_order_acquire) && submap_state_->requestSnapshot(); });
  }

  void requestGlobalMap() {
    wakeIf([&] { return !stop_.load(std::memory_order_acquire) && submap_state_->requestGlobalMap(); });
  }

  PointCloudConstPtr latestGlobalMap() const { return submap_state_->latestGlobalMap(); }

 private:
  // The worker predicate is stop_, a queued frame, or a pending request. update publishes that state
  // under wake_mutex_; notify_one runs only after the lock is released.
  template <typename Update>
  bool wakeIf(Update&& update) {
    bool ready = false;
    {
      std::lock_guard lock(wake_mutex_);
      ready = std::forward<Update>(update)();
    }
    if (ready) wake_cv_.notify_one();
    return ready;
  }

  void start() { worker_ = std::thread([this] { workerLoop(); }); }

  void processSubmaps() {
    auto& submaps = *submap_state_;
    try {
      while (true) {
        {
          std::unique_lock lock(wake_mutex_);
          wake_cv_.wait(lock, [&] {
            return stop_.load(std::memory_order_acquire) || submaps.hasFrames() || submaps.hasRequests();
          });
        }
        submaps.processFrames();
        if (stop_.load(std::memory_order_acquire) && !submaps.hasFrames()) break;
        submaps.processRequests();
      }
      submaps.drain();
    } catch (...) {
      submap_error_ = std::current_exception();
      submap_failed_.store(true, std::memory_order_release);
    }
  }

  void workerLoop() { processSubmaps(); }

  std::unique_ptr<SubmapState> submap_state_;
  std::exception_ptr submap_error_;
  std::atomic<bool> submap_failed_{false};
  std::atomic<bool> stop_{false};
  std::mutex wake_mutex_;
  std::condition_variable wake_cv_;
  std::thread worker_;
};

PoseGraphBackend::PoseGraphBackend(const Config& config) : impl_(std::make_unique<Impl>(config)) {}

PoseGraphBackend::~PoseGraphBackend() = default;

void PoseGraphBackend::finish() { impl_->finish(); }

bool PoseGraphBackend::addInertialFrame(InertialFrame frame) { return impl_->addInertialFrame(std::move(frame)); }
void PoseGraphBackend::setLiveCorrection(const Isometry3d& transform, double stamp, const Eigen::Vector3d& gravity_odom) {
  impl_->setLiveCorrection(transform, stamp, gravity_odom);
}
RevisitExchange& PoseGraphBackend::revisitExchange() { return impl_->revisitExchange(); }
LocalPlaneExchange& PoseGraphBackend::localPlanes() { return impl_->localPlanes(); }

void PoseGraphBackend::recordOdometrySample(const OdomFrameSample& sample) { impl_->recordOdometrySample(sample); }

MapTrajectory PoseGraphBackend::mapTrajectory() const { return impl_->mapTrajectory(); }

Isometry3d PoseGraphBackend::T_map_odom() const { return impl_->correction(); }

PoseGraphStats PoseGraphBackend::stats() const { return impl_->stats(); }

PoseGraphSnapshot PoseGraphBackend::snapshot() const { return impl_->snapshot(); }

void PoseGraphBackend::requestSnapshot() { impl_->requestSnapshot(); }

void PoseGraphBackend::requestGlobalMap() { impl_->requestGlobalMap(); }

PointCloudConstPtr PoseGraphBackend::latestGlobalMap() const { return impl_->latestGlobalMap(); }

}  // namespace sapphire
