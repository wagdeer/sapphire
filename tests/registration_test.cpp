#include <sapphire/backend/archive.hpp>
#include <sapphire/frontend/registration.hpp>

#include <stdexcept>

namespace sapphire {
struct RegistrationTestAccess {
  static const GaussianVoxelMap* update(Registration& registration, double stamp, const Isometry3d& pose,
                                         const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& scan) {
    return registration.updateRevisit(stamp, pose, scan);
  }
};
}  // namespace sapphire

namespace {

using namespace sapphire;

void testPosteriorCovarianceIsSymmetric() {
  iEskf filter;
  filter.SetInitialConditions({}, Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero(), 1.f, Eigen::Vector3f(0.f, 0.f, -9.8f));
  // Prior covariance of the error state.
  auto prior = Eigen::Matrix<float, 18, 18>::Identity().eval();
  // Matrix inversion can leave slightly different upper and lower entries.
  prior(0, 3) = .2f;
  prior(3, 0) = .2001f;
  filter.SetCov(prior);
  filter.UpdateObserve([](const iEskf::KFState&, Eigen::Matrix<float, 6, 6>& h, Eigen::Matrix<float, 6, 1>& r) {
    h.setIdentity();
    r.setZero();
  });
  const auto covariance = filter.GetCov();
  if (covariance != covariance.transpose()) {
    throw std::runtime_error("the observation update must leave a symmetric covariance");
  }
}

struct RevisitFixture {
  RevisitExchange exchange;
  LocalPlaneExchange local_planes;
  Registration tracking{Config{}, exchange, local_planes};
  std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>> scanner;
  std::unique_ptr<GaussianVoxelMap> map = std::make_unique<GaussianVoxelMap>();

  RevisitFixture() {
    // Three mutually orthogonal planes constrain all six pose directions.
    for (int normal = 0; normal < 3; ++normal) {
      for (int a = -3; a <= 3; ++a) {
        for (int b = -3; b <= 3; ++b) {
          Eigen::Vector3f center;
          center[normal] = -4.5f;
          center[(normal + 1) % 3] = a + .5f;
          center[(normal + 2) % 3] = b + .5f;
          scanner.push_back(center);
          if (!map->insert(key(center), {{center, Eigen::Vector3f::Unit(normal), .45f, .05f}, {}})) {
            throw std::runtime_error("test planes overlap");
          }
        }
      }
    }
    tracking.rememberKeyframe(10., Isometry3d::Identity());
  }

  void publish() {
    exchange.publish(std::make_unique<RevisitTarget>(RevisitTarget{std::move(map), 10., Isometry3d::Identity(), Isometry3d::Identity(), 1, 0, 0, 1}));
  }
};

}  // namespace

int main() {
  testPosteriorCovarianceIsSymmetric();
  const auto identity = sapphire::Isometry3d::Identity();
  RevisitFixture immediate;
  immediate.publish();
  if (!sapphire::RegistrationTestAccess::update(immediate.tracking, 10.1, identity, immediate.scanner)) {
    throw std::runtime_error("first independent scan should verify the map");
  }

  RevisitFixture delayed;
  sapphire::RegistrationTestAccess::update(delayed.tracking, 10.1, identity, delayed.scanner);
  delayed.publish();
  auto moved = identity;
  moved.translation().x() = 2.;
  if (!sapphire::RegistrationTestAccess::update(delayed.tracking, 11., moved, {})) {
    throw std::runtime_error("late delivery must use the recorded scan");
  }
  if (!immediate.tracking.globalFromOdom().matrix().isApprox(delayed.tracking.globalFromOdom().matrix(), 1e-12)) {
    throw std::runtime_error("delivery time changed the alignment");
  }

  RevisitFixture expired;
  sapphire::RegistrationTestAccess::update(expired.tracking, 10.1, identity, expired.scanner);
  expired.publish();
  if (sapphire::RegistrationTestAccess::update(expired.tracking, 41., identity, expired.scanner)) {
    throw std::runtime_error("expired scan must not activate historical geometry");
  }
}
