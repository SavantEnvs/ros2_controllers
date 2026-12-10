// Fuzzes PidController: untrusted MultiDOFCommand messages on ~/reference and ~/measured_state
// (dof_names / values / values_dot of mismatched lengths, NaN/inf) interleaved with update()
// cycles (reference ordering, PID computation, command writing).
#include <fuzzer/FuzzedDataProvider.h>

#include "chainable_driver.hpp"
#include "control_msgs/msg/multi_dof_command.hpp"
#include "pid_controller/pid_controller.hpp"

namespace
{
const char * kDofs[] = {"dof1", "dof2", "dof3", "dofX"};

std::shared_ptr<control_msgs::msg::MultiDOFCommand> make_msg(FuzzedDataProvider & f)
{
  auto m = std::make_shared<control_msgs::msg::MultiDOFCommand>();
  const size_t nn = f.ConsumeIntegralInRange<size_t>(0, 4);
  for (size_t i = 0; i < nn; ++i) m->dof_names.emplace_back(kDofs[f.ConsumeIntegralInRange<size_t>(0, 3)]);
  const uint8_t fl = f.ConsumeIntegral<uint8_t>();
  const size_t nv = (fl & 1) ? f.ConsumeIntegralInRange<size_t>(0, 4) : nn;
  const size_t nd = (fl & 2) ? f.ConsumeIntegralInRange<size_t>(0, 4) : ((fl & 4) ? 0 : nn);
  for (size_t i = 0; i < nv; ++i) m->values.push_back(jtc_fuzz::fuzz_double(f, -10.0, 10.0));
  for (size_t i = 0; i < nd; ++i) m->values_dot.push_back(jtc_fuzz::fuzz_double(f, -10.0, 10.0));
  return m;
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
  const size_t ndof = f.ConsumeIntegralInRange<size_t>(1, 3);
  std::vector<std::string> dofs(kDofs, kDofs + ndof);
  const bool two_ifaces = f.ConsumeBool();
  std::vector<std::string> ifaces = two_ifaces ? std::vector<std::string>{"position", "velocity"}
                                               : std::vector<std::string>{"position"};
  const bool external = f.ConsumeBool();
  std::vector<rclcpp::Parameter> ov;
  ov.emplace_back("dof_names", dofs);
  ov.emplace_back("command_interface", std::string(f.ConsumeBool() ? "velocity" : "effort"));
  ov.emplace_back("reference_and_state_interfaces", ifaces);
  ov.emplace_back("use_external_measured_states", external);
  ov.emplace_back("set_current_state_as_first_setpoint", f.ConsumeBool());
  for (const auto & d : dofs)
  {
    ov.emplace_back("gains." + d + ".p", f.ConsumeFloatingPointInRange<double>(0.0, 10.0));
    ov.emplace_back("gains." + d + ".i", f.ConsumeFloatingPointInRange<double>(0.0, 10.0));
    ov.emplace_back("gains." + d + ".d", f.ConsumeFloatingPointInRange<double>(0.0, 10.0));
    ov.emplace_back("gains." + d + ".angle_wraparound", f.ConsumeBool());
    ov.emplace_back("gains." + d + ".feedforward_gain", f.ConsumeFloatingPointInRange<double>(0.0, 2.0));
  }

  pid_controller::PidController c;
  jtc_fuzz::FakeHardware hw;
  if (!jtc_fuzz::bring_up(c, "pid_controller", ov, hw, f))
  {
    jtc_fuzz::shutdown_controller(c);
    return 0;
  }
  auto ref = jtc_fuzz::find_subscription(c.get_node(), "/pid_controller/reference");
  auto meas = jtc_fuzz::find_subscription(c.get_node(), "/pid_controller/measured_state");
  if (!ref || (external && !meas))
  {
    __builtin_trap();  // created in on_configure
  }
  int64_t now = c.get_node()->now().nanoseconds();
  const int nmsgs = f.ConsumeIntegralInRange<int>(1, 4);
  for (int m = 0; m < nmsgs && f.remaining_bytes(); ++m)
  {
    std::shared_ptr<void> r = make_msg(f);
    ref->handle_message(r, rclcpp::MessageInfo());
    if (external)
    {
      std::shared_ptr<void> s = make_msg(f);
      meas->handle_message(s, rclcpp::MessageInfo());
    }
    jtc_fuzz::run_updates(c, hw, f, now, 6);
  }
  jtc_fuzz::shutdown_controller(c);
  return 0;
}
