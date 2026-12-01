#include "recycle_manipulation/arm_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

namespace recycle_manipulation
{

using recycle_kinematics::kArmJoints;

ArmPlanner::ArmPlanner(const recycle_kinematics::RobotModel & model, PlannerConfig config)
: arm_(model), keepout_(model, config.keepout_links, config.keepout_margin), config_(std::move(config))
{
  if (config_.carry.size() != kArmJoints.size()) {
    throw std::runtime_error("carry 자세는 관절 4개여야 함");
  }
  if (!arm_.model().within_limits(carry_pose(0.0), config_.limit_margin)) {
    throw std::runtime_error("carry 자세가 관절 한계(margin 포함) 밖");
  }
}

JointValues ArmPlanner::carry_pose(double yaw) const
{
  JointValues q;
  for (size_t i = 0; i < kArmJoints.size(); ++i) {
    q[kArmJoints[i]] = config_.carry[i];
  }
  q["joint1"] = yaw;
  return q;
}

double ArmPlanner::segment_time(const JointValues & from, const JointValues & to, double speed) const
{
  if (speed <= 0.0) {
    speed = config_.max_speed;
  }
  double delta = 0.0;
  for (const auto & name : kArmJoints) {
    delta = std::max(delta, std::abs(to.at(name) - from.at(name)));
  }
  return std::max(config_.min_segment_time, delta / speed);
}

bool ArmPlanner::collides(const JointValues & q, std::string * why) const
{
  for (const auto & [link, p] : arm_.link_points(q)) {
    const bool tip = link == arm_.tip();
    if (!tip && p.z() < config_.floor_clearance) {
      if (why) {*why = link + " 이(가) 바닥 아래";}
      return true;
    }
    if (tip || link == "link4" || link == "link5") {
      const std::string hit = keepout_.hit(p);
      if (!hit.empty()) {
        if (why) {*why = link + " 이(가) " + hit + " 근처";}
        return true;
      }
    }
  }
  return false;
}

std::optional<JointValues> ArmPlanner::best_ik(
  const Eigen::Vector3d & target, double approach_pitch, const JointValues & near, std::string * why) const
{
  const auto sols = arm_.solve(target, approach_pitch, config_.limit_margin);
  if (sols.empty()) {
    if (why) {
      std::ostringstream ss;
      ss.precision(3);
      ss << std::fixed << "IK 해 없음: (" << target.x() << ", " << target.y() << ", " << target.z()
         << "), pitch " << approach_pitch * 180.0 / M_PI << "°";
      *why = ss.str();
    }
    return std::nullopt;
  }
  std::optional<JointValues> best;
  double best_cost = std::numeric_limits<double>::infinity();
  std::string last;
  for (const auto & s : sols) {
    JointValues q = s.values();
    if (collides(q, &last)) {
      continue;
    }
    double cost = 0.0;
    for (const auto & name : kArmJoints) {
      cost += std::abs(q.at(name) - near.at(name));
    }
    if (cost < best_cost) {
      best_cost = cost;
      best = q;
    }
  }
  if (!best && why) {
    *why = "IK 해가 모두 충돌 근사에 걸림 (" + last + ")";
  }
  return best;
}

std::vector<Waypoint> ArmPlanner::plan_carry(const JointValues & current, std::optional<double> yaw) const
{
  std::vector<Waypoint> out;
  JointValues from = current;
  // 먼저 joint1 은 그대로 두고 팔을 접는다
  JointValues folded = carry_pose(current.at("joint1"));
  out.push_back({"fold", folded, segment_time(from, folded)});
  from = folded;
  JointValues turned = carry_pose(yaw.value_or(0.0));
  out.push_back({"turn", turned, segment_time(from, turned)});
  return out;
}

Plan ArmPlanner::plan_pick(const JointValues & current, const Eigen::Vector3d & target, double pitch) const
{
  Plan plan;
  std::string why;
  const auto q_grasp = best_ik(target, pitch, carry_pose(0.0), &why);
  if (!q_grasp) {
    plan.error = "파지점: " + why;
    return plan;
  }
  // 같은 점을 여러 각도·높이로 시도 (팔 끝이 도달 한계에 가까운 차체 옆 낮은 영역 때문)
  const std::vector<double> pitches{pitch, M_PI / 2, 75 * M_PI / 180, 60 * M_PI / 180, 45 * M_PI / 180};
  auto reach = [&](const Eigen::Vector3d & base_point, const std::vector<double> & heights,
      const JointValues & near) -> std::optional<JointValues> {
      for (double h : heights) {
        for (double ph : pitches) {
          if (auto q = best_ik(base_point + Eigen::Vector3d(0, 0, h), ph, near, &why)) {
            return q;
          }
        }
      }
      return std::nullopt;
    };
  // pregrasp 와 내려가는 중간점: 파지 자세의 실제 도구 축(URDF FK) 을 따라 직선으로.
  // 관절 공간 보간만 하면 손끝이 휘어 내려가며 물체를 칠 수 있어 중간점을 둔다.
  const Eigen::Vector3d tool = arm_.model().fk(arm_.base(), arm_.tip(), *q_grasp).linear().col(0);
  std::vector<JointValues> descent;
  JointValues near = *q_grasp;
  for (double f : {1.0, 2.0 / 3.0, 1.0 / 3.0}) {
    const auto q = best_ik(target - tool * (config_.pregrasp_offset * f), pitch, near, &why);
    if (!q) {
      plan.error = "pregrasp: " + why;
      return plan;
    }
    descent.push_back(*q);
    near = *q;
  }
  // pregrasp 위의 높은 점 (돌기 끝 → 물체 위로 갈 때 물체 위를 쓸지 않게)
  const auto q_above = reach(target, {config_.pregrasp_offset + 0.06, config_.pregrasp_offset + 0.03}, descent[0]);
  // 들기: 원하는 높이가 안 되면 낮춰서. 그래도 안 되면(옆에서 높은 곳을 집은 경우) 조금 들면서 로봇 쪽으로 뺀다
  auto q_lift = reach(target, {config_.lift_height, 0.06, 0.045, 0.03, 0.02}, *q_grasp);
  if (!q_lift) {
    const Eigen::Vector3d back(-tool.x(), -tool.y(), 0.0);
    for (double pull : {0.04, 0.06, 0.08}) {
      if ((q_lift = reach(target + back.normalized() * pull, {0.03, 0.02}, *q_grasp))) {
        break;
      }
    }
  }
  if (!q_lift) {
    plan.error = "lift: " + why;
    return plan;
  }
  const double yaw = q_grasp->at("joint1");
  plan.approach = plan_carry(current, yaw);
  JointValues from = plan.approach.back().joints;
  auto add = [&](std::vector<Waypoint> & wps, const std::string & label, const JointValues & q) {
      wps.push_back({label, q, segment_time(from, q)});
      from = q;
    };
  if (q_above) {
    add(plan.approach, "above", *q_above);
  }
  add(plan.approach, "pregrasp", descent[0]);
  add(plan.approach, "descend", descent[1]);
  add(plan.approach, "descend", descent[2]);
  add(plan.approach, "grasp", *q_grasp);
  // 물체를 든 뒤는 느리게
  plan.retreat.push_back({"lift", *q_lift, segment_time(from, *q_lift, config_.carry_speed)});
  plan.retreat.push_back({"carry", carry_pose(yaw), segment_time(*q_lift, carry_pose(yaw), config_.carry_speed)});
  return plan;
}

Plan ArmPlanner::plan_place(const JointValues & current, const Eigen::Vector3d & target, double pitch) const
{
  Plan plan;
  std::string why;
  const auto q_drop = best_ik(target, pitch, carry_pose(0.0), &why);
  if (!q_drop) {
    plan.error = "놓기 지점: " + why;
    return plan;
  }
  const double yaw = q_drop->at("joint1");
  plan.approach = plan_carry(current, yaw);
  plan.approach.push_back({"drop", *q_drop, segment_time(plan.approach.back().joints, *q_drop)});
  const JointValues carry = carry_pose(yaw);
  plan.retreat.push_back({"carry", carry, segment_time(*q_drop, carry)});
  return plan;
}

}  // namespace recycle_manipulation
