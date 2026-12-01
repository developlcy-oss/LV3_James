// Safety Gate 의 검사 로직. ROS 메시지에 의존하지 않아 단위 테스트가 쉽다.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "recycle_kinematics/arm_kinematics.hpp"

namespace recycle_safety_gate
{

// ---------------------------------------------------------------- 바퀴
struct BaseLimits
{
  double max_linear = 0.15;        // m/s
  double max_angular = 0.8;        // rad/s
  double max_linear_accel = 0.5;   // m/s^2
  double max_angular_accel = 2.0;  // rad/s^2
};

struct Twist2D
{
  double linear = 0.0;
  double angular = 0.0;
};

struct BaseDecision
{
  Twist2D command;
  bool clipped = false;
  bool rejected = false;
  std::string reason;
};

// 요청 속도를 크기 제한 → 이전 출력 대비 가속 제한 순으로 거른다. NaN/Inf 는 거부(0 으로).
BaseDecision limit_base(const Twist2D & request, const Twist2D & previous, double dt, const BaseLimits & limits);
// 목표 0 으로 가속 제한을 지키며 줄인다 (timeout, E-stop 이 아닌 정지)
Twist2D decay_to_zero(const Twist2D & previous, double dt, const BaseLimits & limits);

// ---------------------------------------------------------------- 궤적
struct TrajectoryPoint
{
  std::vector<double> positions;
  std::vector<double> velocities;  // 비어 있어도 됨
  double time_from_start = 0.0;    // s
};

struct Trajectory
{
  std::vector<std::string> joint_names;
  std::vector<TrajectoryPoint> points;
};

struct TrajectoryLimits
{
  double limit_margin = 0.05;        // rad (prismatic 이면 m), URDF 한계를 안쪽으로
  double max_velocity = 0.6;         // rad/s (URDF velocity 보다 크면 URDF 값)
  double min_first_point_time = 0.2; // s
  double max_duration = 60.0;        // s
  // 충돌 근사 (팔만)
  bool check_collision = true;
  double floor_clearance = 0.01;     // m, link2~link5 원점
  double tip_floor_clearance = 0.0;  // m, end_effector_link 원점 (파지 높이가 낮으므로 별도)
  double sample_step = 0.02;         // rad, 보간 샘플 간격
};

struct TrajectoryDecision
{
  bool ok = false;
  std::string reason;
};

class TrajectoryChecker
{
public:
  // allowed_joints: 이 채널이 다룰 관절 (예: joint1..joint4). keepout 은 nullptr 이면 충돌 검사 안 함.
  TrajectoryChecker(
    const recycle_kinematics::RobotModel & model, std::vector<std::string> allowed_joints,
    TrajectoryLimits limits, const recycle_kinematics::KeepOut * keepout = nullptr,
    const recycle_kinematics::ArmKinematics * arm = nullptr);

  // current: 현재 관절 값 (joint_states). allowed_joints 가 모두 있어야 한다.
  // min_first_point_time 을 주면 limits 의 값 대신 쓴다 (연속 스트림 모드). 나머지 검사는 같다.
  TrajectoryDecision check(
    const Trajectory & traj, const recycle_kinematics::JointValues & current,
    std::optional<double> min_first_point_time = std::nullopt) const;

  // 연속 스트림(VLA 처럼 5 Hz 로 작은 한 걸음씩) 판정: 점이 1개이고, 채널의 관절을 모두 담았고, 현재값 대비 이동량이
  // max_step 이하인가. NaN·모르는 관절·현재값 없음이면 false (그러면 일반 검사로 가서 거부된다).
  bool is_small_step(
    const Trajectory & traj, const recycle_kinematics::JointValues & current, double max_step) const;

  const std::vector<std::string> & joints() const { return joints_; }
  // 모델 한계에서 margin 을 뺀 값
  std::pair<double, double> limits(const std::string & joint) const;
  double velocity_limit(const std::string & joint) const;

private:
  std::optional<std::string> collision(const recycle_kinematics::JointValues & q) const;

  const recycle_kinematics::RobotModel & model_;
  std::vector<std::string> joints_;
  TrajectoryLimits limits_;
  const recycle_kinematics::KeepOut * keepout_;
  const recycle_kinematics::ArmKinematics * arm_;
};

}  // namespace recycle_safety_gate
