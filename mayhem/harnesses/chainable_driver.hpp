// Brings up a chainable controller as controller_manager does (init, configure, export its
// reference/state interfaces, loan fake hardware, activate), then lets the harness feed messages
// to its subscriptions and run update() cycles. Every input builds and tears down its own controller.
#pragma once

#include <string>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "jtc_common.hpp"

namespace jtc_fuzz
{
// Returns false when the controller rejected the configuration (not a finding).
inline bool bring_up(
  controller_interface::ChainableControllerInterface & c, const std::string & name,
  const std::vector<rclcpp::Parameter> & ov, FakeHardware & hw, FuzzedDataProvider & f)
{
  if (init_controller(c, "", ov, name) != controller_interface::return_type::OK)
  {
    return false;
  }
  if (c.configure().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
  {
    return false;
  }
  std::ignore = c.export_reference_interfaces();
  std::ignore = c.export_state_interfaces();
  hw.loan_to(c, f);
  return c.get_node()->activate().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
}

inline void run_updates(
  controller_interface::ChainableControllerInterface & c, FakeHardware & hw,
  FuzzedDataProvider & f, int64_t & now, int max_updates)
{
  const rcl_clock_type_t clk = c.get_node()->get_clock()->get_clock_type();
  const int n = f.ConsumeIntegralInRange<int>(1, max_updates);
  for (int u = 0; u < n; ++u)
  {
    const int64_t period = f.ConsumeIntegralInRange<int64_t>(1000000LL, 1000000000LL);
    now += period;
    for (auto & si : hw.state)
    {
      if (f.ConsumeBool())
      {
        std::ignore = si->set_value(fuzz_double(f, -20.0, 20.0));
      }
    }
    c.update(rclcpp::Time(now, clk), rclcpp::Duration(std::chrono::nanoseconds(period)));
  }
}
}  // namespace jtc_fuzz
