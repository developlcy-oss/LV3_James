#include "recycle_mission/grasp_check.hpp"

#include <cmath>
#include <cstdio>

namespace recycle_mission
{

namespace
{
std::string fmt(const Eigen::Vector3d & v)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "(%.3f, %.3f, %.3f)", v.x(), v.y(), v.z());
  return buf;
}
}  // namespace

std::string check_grasp_point(
  const recycle_kinematics::ArmKinematics & arm, const recycle_kinematics::KeepOut & keepout,
  const Eigen::Vector3d & target, double approach_pitch, double object_width, const GraspCheckParams & p)
{
  const std::string box = keepout.hit(target, object_width / 2.0);
  if (!box.empty()) {
    return fmt(target) + " 물체가 " + box + " 충돌 상자와 겹침";
  }
  const auto sols = arm.solve(target, approach_pitch, p.limit_margin);
  if (sols.empty()) {
    return fmt(target) + " IK 해 없음";
  }
  for (const auto & sol : sols) {
    bool ok = true;
    for (const auto & [name, pt] : arm.link_points(sol.values())) {
      if (name != arm.tip() && pt.z() < p.floor_clearance) {
        ok = false;
        break;
      }
      if ((name == "link4" || name == "link5" || name == arm.tip()) && !keepout.hit(pt).empty()) {
        ok = false;
        break;
      }
    }
    if (ok) {
      return "";
    }
  }
  return fmt(target) + " IK 해는 있으나 모두 바닥/차체/카메라와 충돌";
}

std::string check_grasp_cell(
  const recycle_kinematics::ArmKinematics & arm, const recycle_kinematics::KeepOut & keepout,
  const Eigen::Vector3d & target, double approach_pitch, double object_width, const GraspCheckParams & p)
{
  const double t = p.tolerance;
  const Eigen::Vector3d offsets[] = {
    {0, 0, 0}, {t, 0, 0}, {-t, 0, 0}, {0, t, 0}, {0, -t, 0}};
  for (const auto & d : offsets) {
    const std::string r = check_grasp_point(arm, keepout, target + d, approach_pitch, object_width, p);
    if (!r.empty()) {
      return r;
    }
    if (t <= 0.0) {
      break;
    }
  }
  return "";
}

Vec2 unit(const Vec2 & to, const Vec2 & from)
{
  const double dx = to.x - from.x, dy = to.y - from.y, n = std::hypot(dx, dy);
  return n > 1e-9 ? Vec2{dx / n, dy / n} : Vec2{0.0, 1.0};
}

Vec2 grasp_point(const ClassParams & c, const Vec2 & j1, const Vec2 & center)
{
  const Vec2 u = unit(center, j1);
  return {center.x - u.x * c.grasp_inward_m, center.y - u.y * c.grasp_inward_m};
}

std::string check_class_grasp(
  const recycle_kinematics::ArmKinematics & arm, const recycle_kinematics::KeepOut & keepout,
  const ClassParams & c, double joint1_x, const GraspCheckParams & p)
{
  const Vec2 j1{joint1_x, 0.0};
  const Vec2 g = grasp_point(c, j1, c.grasp_cell);
  std::string r = check_grasp_cell(arm, keepout, {g.x, g.y, c.grasp_height_m}, c.approach_pitch_deg * M_PI / 180.0,
    c.grasp_width_m, p);
  if (!r.empty() || c.object_length_m <= 0.0) {
    return r;
  }
  const Vec2 u = unit(c.grasp_cell, j1);
  const Eigen::Vector3d end(c.grasp_cell.x - u.x * c.object_length_m / 2, c.grasp_cell.y - u.y * c.object_length_m / 2,
    c.grasp_height_m);
  const std::string box = keepout.hit(end);
  return box.empty() ? "" : "물체 로봇 쪽 끝 " + fmt(end) + " 이 " + box + " 상자와 겹침 (grasp_cell 을 바깥으로)";
}

}  // namespace recycle_mission
