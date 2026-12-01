#include "recycle_safety_gate/checks.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace recycle_safety_gate
{
namespace
{

double clamp_abs(double v, double limit) { return std::clamp(v, -limit, limit); }

double step_toward(double from, double to, double max_step)
{
  return from + std::clamp(to - from, -max_step, max_step);
}

std::string fmt(double v)
{
  std::ostringstream ss;
  ss.precision(3);
  ss << std::fixed << v;
  return ss.str();
}

}  // namespace

BaseDecision limit_base(const Twist2D & request, const Twist2D & previous, double dt, const BaseLimits & limits)
{
  BaseDecision d;
  if (!std::isfinite(request.linear) || !std::isfinite(request.angular)) {
    d.rejected = true;
    d.reason = "NaN/Inf 속도";
    d.command = decay_to_zero(previous, dt, limits);
    return d;
  }
  Twist2D target{clamp_abs(request.linear, limits.max_linear), clamp_abs(request.angular, limits.max_angular)};
  if (target.linear != request.linear || target.angular != request.angular) {
    d.clipped = true;
    d.reason = "속도 상한";
  }
  dt = std::max(dt, 0.0);
  Twist2D out{step_toward(previous.linear, target.linear, limits.max_linear_accel * dt),
    step_toward(previous.angular, target.angular, limits.max_angular_accel * dt)};
  if (out.linear != target.linear || out.angular != target.angular) {
    d.clipped = true;
    d.reason += d.reason.empty() ? "가속 제한" : ", 가속 제한";
  }
  d.command = out;
  return d;
}

Twist2D decay_to_zero(const Twist2D & previous, double dt, const BaseLimits & limits)
{
  dt = std::max(dt, 0.0);
  return {step_toward(previous.linear, 0.0, limits.max_linear_accel * dt),
    step_toward(previous.angular, 0.0, limits.max_angular_accel * dt)};
}

TrajectoryChecker::TrajectoryChecker(
  const recycle_kinematics::RobotModel & model, std::vector<std::string> allowed_joints,
  TrajectoryLimits limits, const recycle_kinematics::KeepOut * keepout,
  const recycle_kinematics::ArmKinematics * arm)
: model_(model), joints_(std::move(allowed_joints)), limits_(limits), keepout_(keepout), arm_(arm)
{
  for (const auto & name : joints_) {
    const auto & j = model_.joint(name);  // 없으면 throw
    if (!j.lower || !j.upper) {
      throw std::runtime_error(name + " 에 위치 한계가 없음");
    }
  }
}

std::pair<double, double> TrajectoryChecker::limits(const std::string & joint) const
{
  const auto & j = model_.joint(joint);
  return {*j.lower + limits_.limit_margin, *j.upper - limits_.limit_margin};
}

double TrajectoryChecker::velocity_limit(const std::string & joint) const
{
  const auto & j = model_.joint(joint);
  return j.velocity ? std::min(limits_.max_velocity, *j.velocity) : limits_.max_velocity;
}

std::optional<std::string> TrajectoryChecker::collision(const recycle_kinematics::JointValues & q) const
{
  if (!arm_) {
    return std::nullopt;
  }
  for (const auto & [link, p] : arm_->link_points(q)) {
    const bool tip = link == arm_->tip();
    if (p.z() < (tip ? limits_.tip_floor_clearance : limits_.floor_clearance)) {
      return link + " 이(가) 바닥 아래 (z=" + fmt(p.z()) + ")";
    }
    if (keepout_ && (tip || link == "link4" || link == "link5")) {
      const std::string hit = keepout_->hit(p);
      if (!hit.empty()) {
        return link + " 이(가) " + hit + " 상자와 충돌";
      }
    }
  }
  return std::nullopt;
}

bool TrajectoryChecker::is_small_step(
  const Trajectory & traj, const recycle_kinematics::JointValues & current, double max_step) const
{
  // 채널의 모든 관절을 담아야 한다 (일부 관절 goal 은 JTC 설정에 따라 거부될 수 있음)
  if (traj.points.size() != 1 || traj.joint_names.size() != joints_.size() || !std::isfinite(max_step) ||
    max_step <= 0.0)
  {
    return false;
  }
  const auto & pt = traj.points.front();
  if (pt.positions.size() != traj.joint_names.size()) {
    return false;
  }
  for (size_t i = 0; i < traj.joint_names.size(); ++i) {
    const auto & name = traj.joint_names[i];
    if (std::find(joints_.begin(), joints_.end(), name) == joints_.end()) {
      return false;
    }
    const auto it = current.find(name);
    if (it == current.end() || !std::isfinite(it->second) || !std::isfinite(pt.positions[i]) ||
      std::abs(pt.positions[i] - it->second) > max_step + 1e-9)
    {
      return false;
    }
  }
  return true;
}

TrajectoryDecision TrajectoryChecker::check(
  const Trajectory & traj, const recycle_kinematics::JointValues & current,
  std::optional<double> min_first_point_time) const
{
  const double min_first = min_first_point_time.value_or(limits_.min_first_point_time);
  auto fail = [](std::string reason) {return TrajectoryDecision{false, std::move(reason)};};
  if (traj.points.empty()) {
    return fail("빈 궤적");
  }
  if (traj.joint_names.empty()) {
    return fail("joint_names 비어 있음");
  }
  for (const auto & name : traj.joint_names) {
    if (std::find(joints_.begin(), joints_.end(), name) == joints_.end()) {
      return fail("허용되지 않은 관절: " + name);
    }
    if (std::count(traj.joint_names.begin(), traj.joint_names.end(), name) > 1) {
      return fail("관절 이름 중복: " + name);
    }
  }
  for (const auto & name : joints_) {
    if (!current.count(name) || !std::isfinite(current.at(name))) {
      return fail("현재 관절 상태 없음: " + name);
    }
  }

  // 각 점을 전체 관절 값으로 (궤적에 없는 관절은 현재 값 유지)
  std::vector<recycle_kinematics::JointValues> poses;
  std::vector<double> times;
  double prev_t = 0.0;
  for (size_t k = 0; k < traj.points.size(); ++k) {
    const auto & pt = traj.points[k];
    const std::string at = " (점 " + std::to_string(k) + ")";
    if (pt.positions.size() != traj.joint_names.size()) {
      return fail("positions 길이가 joint_names 와 다름" + at);
    }
    if (!pt.velocities.empty() && pt.velocities.size() != traj.joint_names.size()) {
      return fail("velocities 길이가 joint_names 와 다름" + at);
    }
    if (!std::isfinite(pt.time_from_start)) {
      return fail("time_from_start 가 NaN" + at);
    }
    if (k == 0 && pt.time_from_start < min_first) {
      return fail("첫 점 time_from_start " + fmt(pt.time_from_start) + " s < " +
               fmt(min_first) + " s");
    }
    if (k > 0 && pt.time_from_start <= prev_t) {
      return fail("time_from_start 가 증가하지 않음" + at);
    }
    prev_t = pt.time_from_start;
    recycle_kinematics::JointValues q;
    for (const auto & name : joints_) {
      q[name] = current.at(name);
    }
    for (size_t i = 0; i < traj.joint_names.size(); ++i) {
      const std::string & name = traj.joint_names[i];
      const double v = pt.positions[i];
      if (!std::isfinite(v)) {
        return fail(name + " 위치 NaN" + at);
      }
      const auto [lo, hi] = limits(name);
      if (v < lo || v > hi) {
        return fail(name + " = " + fmt(v) + " 가 안전 한계 [" + fmt(lo) + ", " + fmt(hi) + "] 밖" + at);
      }
      if (!pt.velocities.empty()) {
        const double vel = pt.velocities[i];
        if (!std::isfinite(vel) || std::abs(vel) > velocity_limit(name)) {
          return fail(name + " 속도 " + fmt(vel) + " 가 상한 " + fmt(velocity_limit(name)) + " 초과" + at);
        }
      }
      q[name] = v;
    }
    poses.push_back(q);
    times.push_back(pt.time_from_start);
  }
  if (times.back() > limits_.max_duration) {
    return fail("궤적 길이 " + fmt(times.back()) + " s > " + fmt(limits_.max_duration) + " s");
  }

  // 현재 자세 → 점들: 구간 평균 속도와 보간 충돌 검사
  recycle_kinematics::JointValues from = current;
  double t0 = 0.0;
  bool start_in_collision = collision(from).has_value();
  bool escaped = !start_in_collision;
  for (size_t k = 0; k < poses.size(); ++k) {
    const auto & to = poses[k];
    const double dt = times[k] - t0;
    double max_delta = 0.0;
    for (const auto & name : joints_) {
      const double delta = std::abs(to.at(name) - from.at(name));
      if (delta / dt > velocity_limit(name) + 1e-9) {
        return fail(name + " 구간 속도 " + fmt(delta / dt) + " rad/s > " + fmt(velocity_limit(name)) +
                 " (점 " + std::to_string(k) + ", 시간을 늘리세요)");
      }
      max_delta = std::max(max_delta, delta);
    }
    if (arm_ && limits_.check_collision) {
      const int steps = std::max(1, static_cast<int>(std::ceil(max_delta / limits_.sample_step)));
      for (int s = 1; s <= steps; ++s) {
        const double f = static_cast<double>(s) / steps;
        recycle_kinematics::JointValues q;
        for (const auto & name : joints_) {
          q[name] = from.at(name) + f * (to.at(name) - from.at(name));
        }
        const auto hit = collision(q);
        if (!hit) {
          escaped = true;
        } else if (escaped) {
          return fail("충돌 근사: " + *hit + " (점 " + std::to_string(k) + " 로 가는 중)");
        }
      }
    }
    from = to;
    t0 = times[k];
  }
  if (!escaped) {
    return fail("시작 자세가 충돌 영역이고 궤적이 빠져나오지 않음");
  }
  return {true, start_in_collision ? "시작 자세가 충돌 영역 (빠져나오는 궤적이라 허용)" : ""};
}

}  // namespace recycle_safety_gate
