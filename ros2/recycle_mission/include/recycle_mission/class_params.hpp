// 클래스별 파지 설정 (ROS 의존 없음 — grasp_check 와 mission_params 가 같이 쓴다)
#pragma once

#include <string>
#include <vector>

#include "recycle_mission/mission_logic.hpp"

namespace recycle_mission
{

struct ClassParams
{
  std::string name;
  Vec2 grasp_cell;               // base_footprint [m]
  double approach_pitch_deg = 90.0;
  double grasp_height_m = 0.0;   // 파지점(end_effector_link) 의 바닥 기준 높이
  double grasp_width_m = 0.066;  // KeepOut 검사용 물체 폭
  // grasp_cell 은 물체 "중심" 이 올 곳. 누운 물체의 축은 팔 방향(joint1 축에서 바깥)이라고 가정한다.
  double grasp_inward_m = 0.0;   // 파지점을 중심에서 로봇 쪽(팔 방향 안쪽)으로 옮기는 거리 (긴 물체)
  double object_length_m = 0.0;  // 축 방향 길이. >0 이면 로봇 쪽 끝이 차체와 겹치지 않는지 검사
  std::vector<double> bin_pose;  // [x, y, yaw] (bin_frame). 비어 있으면 미측정
  // stations 모드 (발제 경기장)
  double grasp_depth_m = 0.0;           // 물체를 손가락 안쪽 깊이 (ArmTask.grasp_depth_m)
  double grasp_reach_y_m = 0.0;         // >0 이면 이 클래스의 EE 도달 y 한계 (파지 높이마다 다름)
  std::string bin_region;               // region_item_detector 의 수거함 영역 이름 (예: BinCan)
  std::vector<double> bin_verify_pose;  // [x, y, yaw] (map) 수거함 안을 볼 자세
  // [x, y, yaw] (map) stations: Nav2 로 갈 수거함 앞 자세 (비면 bin_pose 뒤 final_pre_m). 이웃 수거함 옆이면
  // 왼쪽 footprint 가 걸려 Nav2 목표가 충돌 상태가 되므로 수거함에서 옆으로 떨어진 곳을 준다. 마지막은 odom 직선
  std::vector<double> bin_approach_pose;
  std::string place_pose = "drop";
};

}  // namespace recycle_mission
