#include <sapphire/config.hpp>
#include <sapphire/odometry/pipeline.hpp>
#include <sapphire/odometry/pipeline2.hpp>
#include <spdlog/spdlog.h>

namespace sapphire {

namespace {

OdometryResult applyGlobalCorrection(const OdomFrameSample& sample, const Isometry3d& T_map_odom) {
  OdometryResult result;
  result.T_world_lidar = T_map_odom * sample.T_odom_lidar;
  result.v_world = T_map_odom.rotation() * sample.v_odom;
  result.stamp = sample.stamp;
  result.converged = sample.converged;
  return result;
}

}  // namespace

OdometryPipeline::OdometryPipeline(const Config& config)
    : pgo_backend_((requireFreshMapDirectory(config.methodB.map_directory), config)),
      pipeline2_(std::make_unique<Pipeline2>(config, pgo_backend_)) {
  spdlog::info("[pipeline] ready: methodB");
}

OdometryPipeline::~OdometryPipeline() = default;

bool OdometryPipeline::initialized() const { return pipeline2_->initialized(); }

const ImuInitializer::Result& OdometryPipeline::imuInitResult() const { return pipeline2_->imuInitResult(); }

size_t OdometryPipeline::keyframeCount() const { return pgo_backend_.stats().keyframes; }

size_t OdometryPipeline::submapTargetRevision() const { return pipeline2_->mapRevision(); }

OdometryResult OdometryPipeline::latestResult() const {
  return applyGlobalCorrection(pipeline2_->latest(), pgo_backend_.T_map_odom());
}

PointCloudConstPtr OdometryPipeline::latestDeskewed() const { return pipeline2_->deskewed(pgo_backend_.T_map_odom()); }

std::optional<OdometryResult> OdometryPipeline::latestPropagatedResult() const {
  const auto sample = pipeline2_->propagated();
  if (!sample) return std::nullopt;
  return applyGlobalCorrection(*sample, pgo_backend_.T_map_odom());
}

Eigen::Vector3d OdometryPipeline::accelBias() const { return pipeline2_->accelBias(); }

Eigen::Vector3d OdometryPipeline::gyroBias() const { return pipeline2_->gyroBias(); }

void OdometryPipeline::pushLidar(const PointCloudConstPtr& points) { pipeline2_->pushLidar(points); }

void OdometryPipeline::pushImu(const ImuData& imu) { pipeline2_->pushImu(imu); }

}  // namespace sapphire
