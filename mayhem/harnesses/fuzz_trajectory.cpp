// Fuzzes joint_trajectory_controller::Trajectory (exported class): update() with a fuzz-built
// JointTrajectory, set_point_before_trajectory_msg(), then sample() at increasing times
// (segment search, spline interpolation, wraparound). Mirrors the controller's call order:
// update() with >=1 point always precedes set_point_before_trajectory_msg().
#include <fuzzer/FuzzedDataProvider.h>
#include <memory>
#include <vector>
#include "joint_trajectory_controller/trajectory.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/duration.hpp"
using trajectory_msgs::msg::JointTrajectoryPoint;
static std::vector<double> vec(FuzzedDataProvider & f, size_t n)
{
  std::vector<double> v(n);
  for (auto & d : v) d = f.ConsumeFloatingPointInRange<double>(-1e3, 1e3);
  return v;
}
extern "C" int LLVMFuzzerTestOneInput(const uint8_t * data, size_t size)
{
  FuzzedDataProvider f(data, size);
  const size_t nj = f.ConsumeIntegralInRange<size_t>(1, 4);
  auto msg = std::make_shared<trajectory_msgs::msg::JointTrajectory>();
  for (size_t j = 0; j < nj; ++j) msg->joint_names.push_back("j" + std::to_string(j));
  msg->header.stamp = rclcpp::Time(f.ConsumeIntegralInRange<int64_t>(0, 5000000000LL), RCL_ROS_TIME);
  const size_t np = f.ConsumeIntegralInRange<size_t>(1, 8);
  int64_t t = 0;
  for (size_t p = 0; p < np; ++p)
  {
    JointTrajectoryPoint pt;
    const uint8_t fl = f.ConsumeIntegral<uint8_t>();
    if (fl & 1) pt.positions = vec(f, nj);
    if (fl & 2) pt.velocities = vec(f, nj);
    if (fl & 4) pt.accelerations = vec(f, nj);
    if (!(fl & 7)) pt.positions = vec(f, nj);
    t += f.ConsumeIntegralInRange<int64_t>(1, 2000000000LL);
    pt.time_from_start = rclcpp::Duration(std::chrono::nanoseconds(t));
    msg->points.push_back(pt);
  }
  JointTrajectoryPoint cur;
  cur.positions = vec(f, nj);
  cur.velocities = vec(f, nj);
  cur.accelerations = vec(f, nj);
  // Contract (JointTrajectoryController): angle wraparound is applied against the first point's
  // positions, and the controller only enables it on joints whose trajectory carries positions, so
  // flags are only set when the first point has positions.
  std::vector<bool> wrap(nj);
  for (size_t j = 0; j < nj; ++j) wrap[j] = f.ConsumeBool() && !msg->points[0].positions.empty();
  rclcpp::Time now(f.ConsumeIntegralInRange<int64_t>(0, 5000000000LL), RCL_ROS_TIME);
  joint_trajectory_controller::Trajectory traj;
  traj.update(msg);
  traj.set_point_before_trajectory_msg(now, cur, wrap);
  const auto method = f.ConsumeBool() ?
    joint_trajectory_controller::interpolation_methods::InterpolationMethod::VARIABLE_DEGREE_SPLINE :
    joint_trajectory_controller::interpolation_methods::InterpolationMethod::NONE;
  int64_t st = now.nanoseconds();
  for (int i = 0; i < 16 && f.remaining_bytes(); ++i)
  {
    st += f.ConsumeIntegralInRange<int64_t>(0, 4000000000LL);
    JointTrajectoryPoint out;
    joint_trajectory_controller::TrajectoryPointConstIter a, b;
    if (traj.sample(rclcpp::Time(st, RCL_ROS_TIME), method, out, a, b))
    {
      // the controller reads every sampled joint value it uses
      volatile double sink = 0;
      for (double v : out.positions) sink = sink + v;
      for (double v : out.velocities) sink = sink + v;
    }
  }
  return 0;
}
