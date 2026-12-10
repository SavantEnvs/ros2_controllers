// Fuzzes DiffDriveController: fuzzed wheel geometry / feedback mode / limits at configure, then a
// stream of untrusted TwistStamped commands on ~/cmd_vel interleaved with update() cycles and
// fuzzed wheel feedback (odometry integration, speed limiter, cmd_vel timeout, NaN/inf handling).
#include <fuzzer/FuzzedDataProvider.h>

#include "chainable_driver.hpp"
#include "diff_drive_controller/diff_drive_controller.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"

extern "C" int LLVMFuzzerInitialize(int *, char ***)
{
  jtc_fuzz::init_ros_once();
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t * data, size_t size)
{
  FuzzedDataProvider f(data, size);
  const size_t per_side = f.ConsumeIntegralInRange<size_t>(1, 2);
  std::vector<std::string> left, right;
  for (size_t i = 0; i < per_side; ++i)
  {
    left.push_back("left_wheel_" + std::to_string(i));
    right.push_back("right_wheel_" + std::to_string(i));
  }
  std::vector<rclcpp::Parameter> ov;
  ov.emplace_back("left_wheel_names", left);
  ov.emplace_back("right_wheel_names", right);
  ov.emplace_back("wheel_separation", jtc_fuzz::fuzz_double(f, 0.0, 2.0));
  ov.emplace_back("wheel_radius", jtc_fuzz::fuzz_double(f, 0.0, 1.0));
  ov.emplace_back("wheel_separation_multiplier", f.ConsumeFloatingPointInRange<double>(0.0, 2.0));
  ov.emplace_back("left_wheel_radius_multiplier", f.ConsumeFloatingPointInRange<double>(0.0, 2.0));
  ov.emplace_back("open_loop", f.ConsumeBool());
  ov.emplace_back("position_feedback", f.ConsumeBool());
  ov.emplace_back("enable_odom_tf", false);
  ov.emplace_back("cmd_vel_timeout", f.ConsumeFloatingPointInRange<double>(0.0, 2.0));
  ov.emplace_back("publish_limited_velocity", f.ConsumeBool());
  ov.emplace_back("velocity_rolling_window_size", static_cast<int64_t>(f.ConsumeIntegralInRange<int>(1, 20)));
  if (f.ConsumeBool())
  {
    ov.emplace_back("linear.x.max_velocity", f.ConsumeFloatingPointInRange<double>(0.0, 5.0));
    ov.emplace_back("linear.x.min_velocity", f.ConsumeFloatingPointInRange<double>(-5.0, 0.0));
    ov.emplace_back("linear.x.max_acceleration", f.ConsumeFloatingPointInRange<double>(0.0, 5.0));
    ov.emplace_back("angular.z.max_velocity", f.ConsumeFloatingPointInRange<double>(0.0, 5.0));
    ov.emplace_back("angular.z.min_velocity", f.ConsumeFloatingPointInRange<double>(-5.0, 0.0));
    ov.emplace_back("angular.z.max_jerk", f.ConsumeFloatingPointInRange<double>(0.0, 5.0));
  }

  diff_drive_controller::DiffDriveController c;
  jtc_fuzz::FakeHardware hw;
  if (!jtc_fuzz::bring_up(c, "diff_drive_controller", ov, hw, f))
  {
    jtc_fuzz::shutdown_controller(c);
    return 0;
  }
  auto sub = jtc_fuzz::find_subscription(c.get_node(), "/diff_drive_controller/cmd_vel");
  if (!sub)
  {
    __builtin_trap();  // created in on_configure
  }
  int64_t now = c.get_node()->now().nanoseconds();
  const int nmsgs = f.ConsumeIntegralInRange<int>(1, 4);
  for (int m = 0; m < nmsgs && f.remaining_bytes(); ++m)
  {
    auto msg = std::make_shared<geometry_msgs::msg::TwistStamped>();
    if (f.ConsumeBool())
    {
      msg->header.stamp = rclcpp::Time(now + f.ConsumeIntegralInRange<int64_t>(-2000000000LL, 2000000000LL));
    }
    msg->twist.linear.x = jtc_fuzz::fuzz_double(f, -3.0, 3.0);
    msg->twist.linear.y = f.ConsumeBool() ? jtc_fuzz::fuzz_double(f, -1.0, 1.0) : 0.0;
    msg->twist.angular.z = jtc_fuzz::fuzz_double(f, -3.0, 3.0);
    std::shared_ptr<void> p = msg;
    sub->handle_message(p, rclcpp::MessageInfo());
    jtc_fuzz::run_updates(c, hw, f, now, 10);
  }
  jtc_fuzz::shutdown_controller(c);
  return 0;
}
