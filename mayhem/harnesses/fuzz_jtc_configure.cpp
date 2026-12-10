// Fuzzes JointTrajectoryController init()/configure() with an untrusted robot_description (URDF)
// and joints / command_interfaces / state_interfaces parameters: the URDF joint lookup, limits and
// continuous-joint detection in on_init, and parameter validation in on_configure.
//
// Input layout: the URDF text is the leading bytes (seed: ros2_control_test_assets'
// minimal_robot_urdf); parameter choices are taken from the trailing bytes (FuzzedDataProvider
// reads integers from the end).
#include <fuzzer/FuzzedDataProvider.h>

#include <string>
#include <vector>

#include "jtc_common.hpp"

namespace
{
const char * kJointVocab[] = {"joint1", "joint2", "joint3", "base_joint", "tool_joint", "nojoint"};
const char * kIfaceVocab[] = {"position", "velocity", "acceleration", "effort", "bogus"};

std::vector<std::string> pick(FuzzedDataProvider & f, const char * const * vocab, size_t nvocab,
                              size_t maxn)
{
  std::vector<std::string> out;
  const size_t n = f.ConsumeIntegralInRange<size_t>(0, maxn);
  for (size_t i = 0; i < n; ++i)
  {
    out.emplace_back(vocab[f.ConsumeIntegralInRange<size_t>(0, nvocab - 1)]);
  }
  return out;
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
  // params from the tail
  auto joints = pick(f, kJointVocab, 6, 4);
  auto cmd = pick(f, kIfaceVocab, 5, 3);
  auto st = pick(f, kIfaceVocab, 5, 3);
  std::vector<rclcpp::Parameter> ov;
  ov.emplace_back("joints", joints);
  ov.emplace_back("command_interfaces", cmd);
  ov.emplace_back("state_interfaces", st);
  ov.emplace_back("allow_partial_joints_goal", f.ConsumeBool());
  ov.emplace_back("open_loop_control", f.ConsumeBool());
  ov.emplace_back("allow_integration_in_goal_trajectories", f.ConsumeBool());
  for (const auto & j : joints)
  {
    ov.emplace_back("gains." + j + ".p", f.ConsumeFloatingPointInRange<double>(0.0, 10.0));
  }
  // the rest is the URDF text
  const std::string urdf = f.ConsumeRemainingBytesAsString();

  jtc_fuzz::JTC c;
  if (jtc_fuzz::init_controller(c, urdf, ov) != controller_interface::return_type::OK)
  {
    return 0;
  }
  c.configure();
  jtc_fuzz::shutdown_controller(c);
  return 0;
}
