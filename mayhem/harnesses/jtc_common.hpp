// Shared helpers for the JointTrajectoryController harnesses: bring up the controller the way
// controller_manager does (init with robot_description + parameter overrides, configure, loan
// interfaces, activate) using only its public interface.
#pragma once

#include <fuzzer/FuzzedDataProvider.h>

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "joint_trajectory_controller/joint_trajectory_controller.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcutils/logging.h"

namespace jtc_fuzz
{

inline void init_ros_once()
{
  if (!rclcpp::ok())
  {
    rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  }
  // Set once before any input and never changed: rejected inputs log an error each, which only
  // slows fuzzing down.
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
}

using JTC = joint_trajectory_controller::JointTrajectoryController;

// init() as controller_manager does it: the controller's own node options + parameter overrides.
inline controller_interface::return_type init_controller(
  controller_interface::ControllerInterfaceBase & c, const std::string & urdf,
  const std::vector<rclcpp::Parameter> & overrides,
  const std::string & name = "joint_trajectory_controller")
{
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = name;
  params.robot_description = urdf;
  params.update_rate = 100;
  params.node_namespace = "";
  params.node_options = c.define_custom_node_options();
  params.node_options.parameter_overrides(overrides);
  params.node_options.start_parameter_event_publisher(false);
  return c.init(params);
}

// Fake hardware: one command + state interface per (joint, type) the controller asked for.
struct FakeHardware
{
  std::vector<hardware_interface::CommandInterface::SharedPtr> cmd;
  std::vector<hardware_interface::StateInterface::SharedPtr> state;

  void loan_to(controller_interface::ControllerInterfaceBase & c, FuzzedDataProvider & f)
  {
    std::vector<hardware_interface::LoanedCommandInterface> lc;
    std::vector<hardware_interface::LoanedStateInterface> ls;
    for (const auto & full : c.command_interface_configuration().names)
    {
      auto slash = full.rfind('/');
      auto ci = std::make_shared<hardware_interface::CommandInterface>(
        full.substr(0, slash), full.substr(slash + 1));
      std::ignore = ci->set_value(f.ConsumeFloatingPointInRange<double>(-10.0, 10.0));
      cmd.push_back(ci);
      lc.emplace_back(ci, nullptr);
    }
    for (const auto & full : c.state_interface_configuration().names)
    {
      auto slash = full.rfind('/');
      auto si = std::make_shared<hardware_interface::StateInterface>(
        full.substr(0, slash), full.substr(slash + 1));
      std::ignore = si->set_value(f.ConsumeFloatingPointInRange<double>(-10.0, 10.0));
      state.push_back(si);
      ls.emplace_back(si, nullptr);
    }
    c.assign_interfaces(std::move(lc), std::move(ls));
  }
};

inline bool is_active(controller_interface::ControllerInterfaceBase & c)
{
  return c.get_lifecycle_id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
}

inline void shutdown_controller(controller_interface::ControllerInterfaceBase & c)
{
  if (!c.get_node())
  {
    return;
  }
  if (is_active(c))
  {
    c.get_node()->deactivate();
  }
  c.release_interfaces();
}

// The controller's own subscription on `topic`. A message is delivered to it through rclcpp's public
// SubscriptionBase::handle_message() (what the executor calls on delivery): deterministic, no
// middleware round-trip.
inline rclcpp::SubscriptionBase::SharedPtr find_subscription(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & topic)
{
  rclcpp::SubscriptionBase::SharedPtr found;
  node->get_node_base_interface()->for_each_callback_group(
    [&](rclcpp::CallbackGroup::SharedPtr group)
    {
      group->collect_all_ptrs(
        [&](const rclcpp::SubscriptionBase::SharedPtr & sub)
        {
          if (sub->get_topic_name() == topic) found = sub;
        },
        [](const rclcpp::ServiceBase::SharedPtr &) {}, [](const rclcpp::ClientBase::SharedPtr &) {},
        [](const rclcpp::TimerBase::SharedPtr &) {}, [](const rclcpp::Waitable::SharedPtr &) {});
    });
  return found;
}

inline double fuzz_double(FuzzedDataProvider & f, double lo, double hi)
{
  // mostly in range, sometimes any double (NaN/inf/huge)
  return f.ConsumeBool() ? f.ConsumeFloatingPoint<double>() : f.ConsumeFloatingPointInRange<double>(lo, hi);
}

}  // namespace jtc_fuzz
