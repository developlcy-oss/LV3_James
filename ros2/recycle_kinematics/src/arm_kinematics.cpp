#include "recycle_kinematics/arm_kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace recycle_kinematics
{
namespace
{

double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// y축 기준 +theta 회전을 (x, z) 평면 벡터에 적용 (URDF 오른손 규칙)
Eigen::Vector2d rot_y(double theta, const Eigen::Vector2d & v)
{
  const double c = std::cos(theta), s = std::sin(theta);
  return {c * v.x() + s * v.y(), -s * v.x() + c * v.y()};
}

Eigen::Vector2d planar(const std::vector<const Joint *> & joints)
{
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  for (const Joint * j : joints) {
    sum += j->origin.translation();
  }
  return {sum.x(), sum.z()};
}

}  // namespace

JointValues IkSolution::values() const
{
  JointValues out;
  for (size_t i = 0; i < kArmJoints.size(); ++i) {
    out[kArmJoints[i]] = q[i];
  }
  return out;
}

ArmKinematics::ArmKinematics(const RobotModel & model, std::string base, std::string tip)
: model_(model), base_(std::move(base)), tip_(std::move(tip))
{
  auto chain = model_.chain(base_, tip_);
  std::vector<std::string> movable;
  for (const Joint * j : chain) {
    if (j->movable()) {
      movable.push_back(j->name);
    }
  }
  if (movable != std::vector<std::string>(kArmJoints.begin(), kArmJoints.end())) {
    throw std::runtime_error("팔 가동 관절이 joint1..joint4 와 다름");
  }
  auto index = [&chain](const std::string & name) {
      return static_cast<size_t>(std::find_if(chain.begin(), chain.end(),
             [&name](const Joint * j) {return j->name == name;}) - chain.begin());
    };
  const size_t i1 = index("joint1"), i2 = index("joint2"), i3 = index("joint3"), i4 = index("joint4");
  if (!chain[i1]->axis.isApprox(Eigen::Vector3d::UnitZ())) {
    throw std::runtime_error("joint1 축이 z 가 아님");
  }
  for (size_t i : {i2, i3, i4}) {
    if (!chain[i]->axis.isApprox(Eigen::Vector3d::UnitY())) {
      throw std::runtime_error(chain[i]->name + " 축이 y 가 아님");
    }
  }
  for (size_t i = i1 + 1; i < chain.size(); ++i) {
    if (!chain[i]->origin.linear().isApprox(Eigen::Matrix3d::Identity()) ||
      std::abs(chain[i]->origin.translation().y()) > 1e-9)
    {
      throw std::runtime_error(chain[i]->name + " 원점이 팔 평면 밖이거나 회전이 있음");
    }
  }
  Eigen::Isometry3d t_j1 = model_.fk(base_, chain[i1]->parent) * chain[i1]->origin;
  if (!t_j1.linear().isApprox(Eigen::Matrix3d::Identity())) {
    throw std::runtime_error("joint1 프레임이 base 와 평행하지 않음");
  }
  j1_origin_ = t_j1.translation();
  auto slice = [&chain](size_t from, size_t to) {
      return std::vector<const Joint *>(chain.begin() + from, chain.begin() + to);
    };
  j2 = planar(slice(i1 + 1, i2 + 1));
  a = planar(slice(i2 + 1, i3 + 1));
  b = planar(slice(i3 + 1, i4 + 1));
  c = planar(slice(i4 + 1, chain.size()));
}

std::vector<IkSolution> ArmKinematics::solve(
  const Eigen::Vector3d & target, double approach_pitch, double limit_margin, bool outward_only,
  double pos_tol, double ang_tol) const
{
  const Eigen::Vector3d p = target - j1_origin_;
  const double horiz = std::hypot(p.x(), p.y());
  const double yaw = horiz > 1e-9 ? std::atan2(p.y(), p.x()) : 0.0;
  const double phi = approach_pitch;
  struct Branch { double q1, r, s; };
  // 앞쪽 가지와 joint1 을 반 바퀴 돌린 가지. 평면 각 s = q2+q3+q4 가 phi 면 도구가 바깥, pi-phi 면 안쪽을 향한다.
  std::vector<Branch> branches{{yaw, horiz, phi}, {wrap(yaw + M_PI), -horiz, M_PI - phi}};
  if (!outward_only) {
    branches.push_back({yaw, horiz, M_PI - phi});
    branches.push_back({wrap(yaw + M_PI), -horiz, phi});
  }
  const double A = a.dot(b);
  const double B = a.x() * b.y() - a.y() * b.x();
  const double rho = std::hypot(A, B);
  std::vector<IkSolution> out;
  for (const auto & br : branches) {
    const Eigen::Vector2d w = Eigen::Vector2d(br.r, p.z()) - rot_y(br.s, c);
    const Eigen::Vector2d d = w - j2;
    const double k = (d.squaredNorm() - a.squaredNorm() - b.squaredNorm()) / 2.0;
    if (rho < 1e-12 || std::abs(k / rho) > 1.0) {
      continue;
    }
    const double delta = std::atan2(B, A);
    for (int sign : {1, -1}) {
      const double q3 = wrap(delta + sign * std::acos(k / rho));
      const Eigen::Vector2d v = a + rot_y(q3, b);
      // rot_y 는 표준 반시계 회전의 반대 방향이므로 각도 차의 부호가 뒤집힌다
      const double q2 = wrap(std::atan2(v.y(), v.x()) - std::atan2(d.y(), d.x()));
      const double q4 = wrap(br.s - q2 - q3);
      const std::array<double, 4> q{br.q1, q2, q3, q4};
      IkSolution sol;
      sol.q = q;
      if (!model_.within_limits(sol.values(), limit_margin)) {
        continue;
      }
      sol = verify(q, target, approach_pitch);
      if (sol.position_error <= pos_tol && sol.approach_error <= ang_tol) {
        out.push_back(sol);
      }
    }
  }
  return out;
}

IkSolution ArmKinematics::verify(
  const std::array<double, 4> & q, const Eigen::Vector3d & target, double approach_pitch) const
{
  IkSolution sol;
  sol.q = q;
  const Eigen::Isometry3d t = model_.fk(base_, tip_, sol.values());
  sol.position_error = (t.translation() - target).norm();
  const Eigen::Vector3d tool = t.linear().col(0);
  const double pitch = std::atan2(-tool.z(), std::hypot(tool.x(), tool.y()));
  sol.approach_error = std::abs(pitch - approach_pitch);
  return sol;
}

std::vector<std::pair<std::string, Eigen::Vector3d>> ArmKinematics::link_points(const JointValues & q) const
{
  std::vector<std::pair<std::string, Eigen::Vector3d>> out;
  for (const std::string & link : {std::string("link2"), std::string("link3"), std::string("link4"),
      std::string("link5"), tip_})
  {
    out.emplace_back(link, model_.fk(base_, link, q).translation());
  }
  return out;
}

double finger_gap(const RobotModel & model, double q)
{
  const JointValues v{{"gripper_left_joint", q}};
  const Eigen::Vector3d l = model.fk("link5", "gripper_left_link", v).translation();
  const Eigen::Vector3d r = model.fk("link5", "gripper_right_link", v).translation();
  return (l - r).norm();
}

}  // namespace recycle_kinematics
