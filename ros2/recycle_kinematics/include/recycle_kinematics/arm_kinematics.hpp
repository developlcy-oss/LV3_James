// OpenManipulator-X 4축 팔의 해석적 IK (위치 + 접근 각도).
// 구조(joint1 = z 회전, joint2~4 = 같은 y 평면 회전)를 URDF 에서 검사하고, 다르면 생성자가 throw 한다.
// 모든 해는 RobotModel::fk 로 다시 계산해 허용 오차 안의 것만 돌려준다.
// tools/analysis/arm_ik.py 와 같은 알고리즘이다.
#pragma once

#include <array>
#include <string>
#include <vector>

#include "recycle_kinematics/robot_model.hpp"

namespace recycle_kinematics
{

inline const std::array<std::string, 4> kArmJoints{"joint1", "joint2", "joint3", "joint4"};

struct IkSolution
{
  std::array<double, 4> q{};
  double position_error = 0.0;
  double approach_error = 0.0;  // rad
  JointValues values() const;
};

class ArmKinematics
{
public:
  explicit ArmKinematics(
    const RobotModel & model, std::string base = "base_footprint", std::string tip = "end_effector_link");

  // target: base 기준 [m]. approach_pitch: 도구 x축이 수평 아래로 기운 각도 (0 = 수평, pi/2 = 수직 아래).
  // limit_margin 만큼 관절 한계를 안쪽으로 줄여 검사한다.
  std::vector<IkSolution> solve(
    const Eigen::Vector3d & target, double approach_pitch, double limit_margin = 0.0,
    bool outward_only = true, double pos_tol = 1e-4, double ang_tol = 1e-3) const;

  IkSolution verify(const std::array<double, 4> & q, const Eigen::Vector3d & target, double approach_pitch) const;

  // 충돌 근사 검사용 점: link2..link5 원점과 tip (base 기준)
  std::vector<std::pair<std::string, Eigen::Vector3d>> link_points(const JointValues & q) const;

  const RobotModel & model() const { return model_; }
  const std::string & base() const { return base_; }
  const std::string & tip() const { return tip_; }
  const Eigen::Vector3d & joint1_origin() const { return j1_origin_; }
  // 평면 벡터 (x, z): joint2 위치, a = j2→j3, b = j3→j4, c = j4→tip
  Eigen::Vector2d j2, a, b, c;

private:
  RobotModel model_;  // 값으로 보관 (수명 문제 방지)
  std::string base_;
  std::string tip_;
  Eigen::Vector3d j1_origin_;  // joint1 회전축 위치 (base 기준)
};

// gripper_left_joint = q 일 때 좌우 손가락 링크 원점 간격 [m] (mimic 반영)
double finger_gap(const RobotModel & model, double q);

}  // namespace recycle_kinematics
