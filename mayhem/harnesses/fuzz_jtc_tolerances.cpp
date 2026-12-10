// Fuzzes joint_trajectory_controller's FollowJointTrajectory goal tolerance handling (exported
// tolerances.hpp): get_segment_tolerances() with a fuzz-built goal (path/goal tolerances by joint
// name, goal_time_tolerance) against the configured joints and defaults, then the per-joint state
// and goal tolerance checks the controller runs in update().
#include <fuzzer/FuzzedDataProvider.h>

#include <string>
#include <vector>

#include "jtc_common.hpp"
#include "joint_trajectory_controller/tolerances.hpp"

namespace
{
const char * kNames[] = {"joint1", "joint2", "joint3", "jointX", ""};

void fill(FuzzedDataProvider & f, std::vector<control_msgs::msg::JointTolerance> & v)
{
  const size_t n = f.ConsumeIntegralInRange<size_t>(0, 5);
  for (size_t i = 0; i < n; ++i)
  {
    control_msgs::msg::JointTolerance t;
    t.name = kNames[f.ConsumeIntegralInRange<size_t>(0, 4)];
    t.position = jtc_fuzz::fuzz_double(f, -2.0, 2.0);
    t.velocity = jtc_fuzz::fuzz_double(f, -2.0, 2.0);
    t.acceleration = jtc_fuzz::fuzz_double(f, -2.0, 2.0);
    v.push_back(t);
  }
}
}  // namespace

extern "C" int LLVMFuzzerInitialize(int *, char ***)
{
  // set once, never changed: rejected goals log an error each, which only slows fuzzing down
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t * data, size_t size)
{
  FuzzedDataProvider f(data, size);
  const size_t nj = f.ConsumeIntegralInRange<size_t>(1, 3);
  std::vector<std::string> joints(kNames, kNames + nj);

  joint_trajectory_controller::SegmentTolerances defaults(nj);
  defaults.goal_time_tolerance = f.ConsumeFloatingPointInRange<double>(0.0, 5.0);
  for (size_t j = 0; j < nj; ++j)
  {
    defaults.state_tolerance[j].position = f.ConsumeFloatingPointInRange<double>(0.0, 1.0);
    defaults.goal_state_tolerance[j].position = f.ConsumeFloatingPointInRange<double>(0.0, 1.0);
    defaults.goal_state_tolerance[j].velocity = f.ConsumeFloatingPointInRange<double>(0.0, 1.0);
  }

  control_msgs::action::FollowJointTrajectory::Goal goal;
  goal.trajectory.joint_names = joints;
  fill(f, goal.path_tolerance);
  fill(f, goal.goal_tolerance);
  goal.goal_time_tolerance =
    rclcpp::Duration(std::chrono::nanoseconds(f.ConsumeIntegralInRange<int64_t>(-2000000000LL, 2000000000LL)));

  rclcpp::Logger logger = rclcpp::get_logger("fuzz_jtc_tolerances");
  auto active = joint_trajectory_controller::get_segment_tolerances(logger, defaults, goal, joints);

  // the controller's per-cycle checks over a state error of dof size
  trajectory_msgs::msg::JointTrajectoryPoint err;
  err.positions.resize(nj);
  if (f.ConsumeBool()) err.velocities.resize(nj);
  if (f.ConsumeBool()) err.accelerations.resize(nj);
  for (auto * v : {&err.positions, &err.velocities, &err.accelerations})
    for (auto & d : *v) d = jtc_fuzz::fuzz_double(f, -1.0, 1.0);
  volatile bool ok = true;
  for (size_t j = 0; j < nj && j < active.state_tolerance.size(); ++j)
  {
    ok = joint_trajectory_controller::check_state_tolerance_per_joint(err, j, active.state_tolerance[j]);
    if (j < active.goal_state_tolerance.size())
      ok = joint_trajectory_controller::check_state_tolerance_per_joint(err, j, active.goal_state_tolerance[j]);
  }
  return 0;
}
