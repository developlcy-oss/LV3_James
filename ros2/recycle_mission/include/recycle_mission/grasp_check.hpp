// 클래스별 grasp_cell 이 팔로 집을 수 있는 곳인지 시작 시 검사한다.
// tools/analysis/reach_fov.py 의 reachable() 과 같은 조건: IK 해가 있고, 목표점(물체 반지름 포함)이
// KeepOut(base_link, camera_link) 밖이고, 링크 원점이 바닥보다 위이며 link4/link5/tip 이 KeepOut 밖.
#pragma once

#include <string>

#include <Eigen/Core>

#include "recycle_kinematics/arm_kinematics.hpp"
#include "recycle_mission/class_params.hpp"

namespace recycle_mission
{

struct GraspCheckParams
{
  double floor_clearance = 0.01;  // [m] tip 을 뺀 링크 원점의 최소 높이
  double limit_margin = 0.0;      // [rad] 관절 한계를 안쪽으로
  double tolerance = 0.0;         // [m] cell 주변 ±tolerance (x, y 4 점) 도 같이 검사
};

// 통과하면 빈 문자열, 아니면 사유.
std::string check_grasp_point(
  const recycle_kinematics::ArmKinematics & arm, const recycle_kinematics::KeepOut & keepout,
  const Eigen::Vector3d & target, double approach_pitch, double object_width, const GraspCheckParams & p);

std::string check_grasp_cell(
  const recycle_kinematics::ArmKinematics & arm, const recycle_kinematics::KeepOut & keepout,
  const Eigen::Vector3d & target, double approach_pitch, double object_width, const GraspCheckParams & p);

// from → to 단위 벡터 (같으면 +y)
Vec2 unit(const Vec2 & to, const Vec2 & from);
// 물체 중심 center 와 joint1 축 위치 j1 (같은 좌표계) → 파지점 (중심에서 팔 방향 안쪽으로 grasp_inward_m)
Vec2 grasp_point(const ClassParams & c, const Vec2 & j1, const Vec2 & center);
// 클래스 설정 전체 검사: 파지점 IK·KeepOut (±tolerance) + 물체 로봇 쪽 끝이 차체 상자 밖인지. 빈 문자열 = 통과
std::string check_class_grasp(
  const recycle_kinematics::ArmKinematics & arm, const recycle_kinematics::KeepOut & keepout,
  const ClassParams & c, double joint1_x, const GraspCheckParams & p);

}  // namespace recycle_mission
