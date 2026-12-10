// Fuzzes a running JointTrajectoryController with untrusted JointTrajectory messages on its
// ~/joint_trajectory topic, then drives update() (the real-time loop) with fuzzed periods and
// hardware feedback: topic_callback -> validate_trajectory_msg, fill_partial_goal, sort,
// trajectory replacement/blending, and Trajectory::sample/interpolation inside update().
//
// The message is handed to the controller's own subscription through rclcpp's public
// SubscriptionBase::handle_message() (what the executor calls on delivery), so no middleware
// round-trip or timing is involved and each input is deterministic.
//
// State: rclcpp is initialised once; every input builds, runs and tears down its own controller.
#include <fuzzer/FuzzedDataProvider.h>

#include <memory>
#include <string>
#include <vector>

#include "jtc_common.hpp"
#include "ros2_control_test_assets/descriptions.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace
{
const char * kJoints[] = {"joint1", "joint2", "joint3"};
const std::vector<std::vector<std::string>> kCmdSets = {
  {"position"}, {"velocity"}, {"effort"}, {"position", "velocity"},
  {"position", "velocity", "acceleration"}, {"position", "effort"}};
const std::vector<std::vector<std::string>> kStateSets = {
  {"position"}, {"position", "velocity"}, {"position", "velocity", "acceleration"}};

std::vector<double> values(FuzzedDataProvider & f, size_t n)
{
  std::vector<double> v(n);
  for (auto & d : v)
  {
    d = f.ConsumeBool() ? f.ConsumeFloatingPoint<double>()
                        : f.ConsumeFloatingPointInRange<double>(-4.0, 4.0);
  }
  return v;
}

std::shared_ptr<trajectory_msgs::msg::JointTrajectory> make_msg(
  FuzzedDataProvider & f, int64_t now_ns)
{
  auto msg = std::make_shared<trajectory_msgs::msg::JointTrajectory>();
  const size_t nnames = f.ConsumeIntegralInRange<size_t>(0, 4);
  for (size_t i = 0; i < nnames; ++i)
  {
    const uint8_t k = f.ConsumeIntegralInRange<uint8_t>(0, 3);
    msg->joint_names.emplace_back(k < 3 ? kJoints[k] : "jointX");
  }
  if (f.ConsumeBool())
  {
    msg->header.stamp =
      rclcpp::Time(now_ns + f.ConsumeIntegralInRange<int64_t>(-1000000000LL, 1000000000LL));
  }
  const size_t npts = f.ConsumeIntegralInRange<size_t>(0, 6);
  int64_t t = 0;
  for (size_t p = 0; p < npts; ++p)
  {
    trajectory_msgs::msg::JointTrajectoryPoint pt;
    const uint8_t fl = f.ConsumeIntegral<uint8_t>();
    auto sz = [&](int bit) -> size_t
    {
      if (!(fl & (1 << bit))) return 0;
      // usually one value per named joint; sometimes a wrong count
      return (fl & 0x80) ? f.ConsumeIntegralInRange<size_t>(0, 5) : nnames;
    };
    pt.positions = values(f, sz(0));
    pt.velocities = values(f, sz(1));
    pt.accelerations = values(f, sz(2));
    pt.effort = values(f, sz(3));
    t += f.ConsumeIntegralInRange<int64_t>((fl & 0x40) ? -100000000LL : 0, 2000000000LL);
    pt.time_from_start = rclcpp::Duration(std::chrono::nanoseconds(t));
    msg->points.push_back(pt);
  }
  return msg;
}
}  // namespace

extern "C" int LLVMFuzzerInitialize(int *, char ***)
{
  jtc_fuzz::init_ros_once();
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t * data, size_t size)
{
  FuzzedDataProvider f(data, size);

  const auto & cmd = kCmdSets[f.ConsumeIntegralInRange<size_t>(0, kCmdSets.size() - 1)];
  const auto & st = kStateSets[f.ConsumeIntegralInRange<size_t>(0, kStateSets.size() - 1)];
  std::vector<std::string> joints(std::begin(kJoints), std::end(kJoints));
  std::vector<rclcpp::Parameter> ov;
  ov.emplace_back("joints", joints);
  ov.emplace_back("command_interfaces", cmd);
  ov.emplace_back("state_interfaces", st);
  ov.emplace_back("allow_partial_joints_goal", f.ConsumeBool());
  ov.emplace_back("allow_trajectory_replacement", f.ConsumeBool());
  ov.emplace_back("interpolate_from_desired_state", f.ConsumeBool());
  ov.emplace_back("open_loop_control", f.ConsumeBool());
  ov.emplace_back("allow_integration_in_goal_trajectories", f.ConsumeBool());
  ov.emplace_back("allow_nonzero_velocity_at_trajectory_end", f.ConsumeBool());
  ov.emplace_back("interpolation_method", std::string(f.ConsumeBool() ? "splines" : "none"));
  for (const auto & j : joints)
  {
    ov.emplace_back("gains." + j + ".p", f.ConsumeFloatingPointInRange<double>(0.0, 5.0));
  }
  // joint1 continuous (angle wraparound) in the second description
  const std::string & urdf = f.ConsumeBool() ? ros2_control_test_assets::minimal_robot_urdf
                                              : ros2_control_test_assets::minimal_robot_urdf_no_limits;

  jtc_fuzz::JTC c;
  if (jtc_fuzz::init_controller(c, urdf, ov) != controller_interface::return_type::OK)
  {
    return 0;
  }
  const auto & s = c.configure();
  if (s.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
  {
    return 0;
  }
  jtc_fuzz::FakeHardware hw;
  hw.loan_to(c, f);
  if (c.get_node()->activate().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
  {
    jtc_fuzz::shutdown_controller(c);
    return 0;
  }
  auto sub = jtc_fuzz::find_subscription(c.get_node(), "/joint_trajectory_controller/joint_trajectory");
  if (!sub)
  {
    __builtin_trap();  // the controller always creates this subscription in on_configure
  }

  int64_t now = c.get_node()->now().nanoseconds();
  const rcl_clock_type_t clk = c.get_node()->get_clock()->get_clock_type();
  const int nmsgs = f.ConsumeIntegralInRange<int>(1, 3);
  for (int m = 0; m < nmsgs && f.remaining_bytes(); ++m)
  {
    std::shared_ptr<void> msg = make_msg(f, now);
    sub->handle_message(msg, rclcpp::MessageInfo());
    const int nupd = f.ConsumeIntegralInRange<int>(1, 12);
    for (int u = 0; u < nupd; ++u)
    {
      const int64_t period = f.ConsumeIntegralInRange<int64_t>(1000000LL, 1500000000LL);
      now += period;
      for (auto & si : hw.state)
      {
        if (f.ConsumeBool())
        {
          std::ignore = si->set_value(f.ConsumeFloatingPointInRange<double>(-6.0, 6.0));
        }
      }
      c.update(rclcpp::Time(now, clk), rclcpp::Duration(std::chrono::nanoseconds(period)));
    }
  }
  jtc_fuzz::shutdown_controller(c);
  return 0;
}
