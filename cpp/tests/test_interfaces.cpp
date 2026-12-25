// Checks that the four interfaces compose using only common types. The classes
// here are canned test doubles, not algorithms.

#include <gtest/gtest.h>

#include <limits>
#include <memory>
#include <type_traits>
#include <utility>

#include "quadnav/allocation/core_actuator_allocator.hpp"
#include "quadnav/control/core_controller.hpp"
#include "quadnav/planning/core_planner.hpp"
#include "quadnav/trajectory/core_trajectory_generator.hpp"

namespace quadnav {
namespace {

class DirectPlanner final : public CorePlanner {
 public:
  PlanResult plan(const Map3D& map, const PlanRequest& request) override {
    validate(map);
    return {PlanStatus::kSuccess, {{request.start, request.goal}}, ""};
  }
};

class FixedTrajectory final : public CoreTrajectory {
 public:
  explicit FixedTrajectory(Eigen::Vector3d end) : end_(std::move(end)) {}
  double duration() const override { return 0.0; }
  TrajectoryPoint sample(double) const override {
    TrajectoryPoint point;
    point.position = end_;
    return point;
  }

 private:
  Eigen::Vector3d end_;
};

class FixedGenerator final : public CoreTrajectoryGenerator {
 public:
  TrajectoryResult generate(const Map3D&, const TrajectoryRequest& request) override {
    validate(request.path);
    return {TrajectoryStatus::kSuccess,
            std::make_unique<FixedTrajectory>(request.path.waypoints.back()), ""};
  }
};

class HeightController final : public CoreController {
 public:
  void reset() override {}
  WrenchCommand update(double, const VehicleState& state, const TrajectoryPoint& ref) override {
    validate(state);
    return {ref.position.z() - state.position.z(), Eigen::Vector3d::Zero()};
  }
};

class EqualAllocator final : public CoreActuatorAllocator {
 public:
  AllocationResult allocate(const WrenchCommand& wrench) const override {
    return {{Eigen::Vector4d::Constant(wrench.collective_thrust / 4.0)}, wrench, false};
  }
};

TEST(Interfaces, ComposeFromMapToActuatorCommand) {
  Map3D map;
  map.bounds.max = {5.0, 5.0, 5.0};
  const std::unique_ptr<CorePlanner> planner = std::make_unique<DirectPlanner>();
  std::unique_ptr<CoreTrajectoryGenerator> generator = std::make_unique<FixedGenerator>();
  const std::unique_ptr<CoreController> controller = std::make_unique<HeightController>();
  const std::unique_ptr<CoreActuatorAllocator> allocator = std::make_unique<EqualAllocator>();

  PlanResult plan = planner->plan(map, {{0.0, 0.0, 0.0}, {0.0, 0.0, 4.0}, 0.1});
  ASSERT_EQ(plan.status, PlanStatus::kSuccess);

  TrajectoryRequest request;
  request.path = std::move(plan.path);
  const TrajectoryResult result = generator->generate(map, request);
  ASSERT_EQ(result.status, TrajectoryStatus::kSuccess);

  // The trajectory must outlive everything that produced it.
  generator.reset();
  request = {};
  const auto reference = result.trajectory->sample(std::numeric_limits<double>::infinity());

  controller->reset();
  const auto allocation = allocator->allocate(controller->update(0.0, VehicleState{}, reference));
  EXPECT_EQ(allocation.command.rotor_speeds, Eigen::Vector4d::Ones());
}

TEST(Interfaces, FailureIsTheDefaultResult) {
  EXPECT_NE(PlanResult{}.status, PlanStatus::kSuccess);
  EXPECT_NE(TrajectoryResult{}.status, TrajectoryStatus::kSuccess);
  EXPECT_EQ(TrajectoryResult{}.trajectory, nullptr);
}

TEST(Interfaces, AreAbstractAndSafeToDeleteThroughBase) {
  EXPECT_TRUE(std::is_abstract_v<CorePlanner> && std::has_virtual_destructor_v<CorePlanner>);
  EXPECT_TRUE(std::is_abstract_v<CoreTrajectory> && std::has_virtual_destructor_v<CoreTrajectory>);
  EXPECT_TRUE(std::is_abstract_v<CoreTrajectoryGenerator> &&
              std::has_virtual_destructor_v<CoreTrajectoryGenerator>);
  EXPECT_TRUE(std::is_abstract_v<CoreController> && std::has_virtual_destructor_v<CoreController>);
  EXPECT_TRUE(std::is_abstract_v<CoreActuatorAllocator> &&
              std::has_virtual_destructor_v<CoreActuatorAllocator>);
}

}  // namespace
}  // namespace quadnav
