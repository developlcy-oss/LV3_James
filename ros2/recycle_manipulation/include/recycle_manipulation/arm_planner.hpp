// pick/place 를 관절 경유점 목록으로 바꾼다. ROS 에 의존하지 않는다.
//
// 원칙 (upstream tools/arm_pose.py 의 2단 이동과 같은 생각):
//  - joint1 회전은 팔을 접은 운반 자세에서만 한다 (팔을 편 채 돌며 카메라·차체를 치지 않게)
//  - 파지점 위 pregrasp → 파지 → 들기 순서
//  - 각 구간 시간은 가장 많이 움직이는 관절 기준 max_speed 로 정한다 (Gate 상한보다 낮게)
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "recycle_kinematics/arm_kinematics.hpp"

namespace recycle_manipulation
{

using recycle_kinematics::JointValues;

struct Waypoint
{
  std::string label;
  JointValues joints;  // joint1..joint4
  double duration;     // 이전 점에서 오는 시간 [s]
};

struct PlannerConfig
{
  std::vector<double> carry{0.0, -1.0, 0.7, 0.3};  // SRDF home 과 같은 접힌 자세 (joint1 은 덮어씀)
  double pregrasp_offset = 0.06;  // m, 접근 방향 반대로
  double lift_height = 0.08;      // m
  double max_speed = 0.4;         // rad/s
  double carry_speed = 0.2;       // rad/s, 물체를 든 뒤 (빠르면 Isaac 에서 물체가 튕겨 나갔다)
  double min_segment_time = 1.0;  // s
  double limit_margin = 0.06;     // rad, Gate(0.05) 보다 약간 안쪽
  double floor_clearance = 0.01;
  std::vector<std::string> keepout_links{"base_link", "camera_link"};
  double keepout_margin = 0.025;
};

struct Plan
{
  std::vector<Waypoint> approach;  // 파지/놓기 지점까지
  std::vector<Waypoint> retreat;   // 그리퍼 동작 뒤 운반 자세까지
  std::string error;               // 비어 있지 않으면 실패
  bool ok() const { return error.empty(); }
};

class ArmPlanner
{
public:
  ArmPlanner(const recycle_kinematics::RobotModel & model, PlannerConfig config);

  // target: base_footprint 기준 파지점. current: 현재 관절 값
  Plan plan_pick(const JointValues & current, const Eigen::Vector3d & target, double approach_pitch) const;
  // 놓기: target 위치에서 그리퍼를 연다 (들어 올리는 구간 없음)
  Plan plan_place(const JointValues & current, const Eigen::Vector3d & target, double approach_pitch) const;
  // 운반 자세(joint1 = yaw)로. yaw 생략 시 현재 joint1 유지 후 0 으로
  std::vector<Waypoint> plan_carry(const JointValues & current, std::optional<double> yaw) const;

  // IK 해 중 현재와 가장 가깝고 충돌 근사를 통과하는 것
  std::optional<JointValues> best_ik(
    const Eigen::Vector3d & target, double approach_pitch, const JointValues & near, std::string * why) const;

  const recycle_kinematics::ArmKinematics & kinematics() const { return arm_; }
  const PlannerConfig & config() const { return config_; }

private:
  JointValues carry_pose(double yaw) const;
  double segment_time(const JointValues & from, const JointValues & to, double speed = 0.0) const;
  bool collides(const JointValues & q, std::string * why) const;

  recycle_kinematics::ArmKinematics arm_;
  recycle_kinematics::KeepOut keepout_;
  PlannerConfig config_;
};

}  // namespace recycle_manipulation
