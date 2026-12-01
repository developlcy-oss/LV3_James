// mission_manager 파라미터 선언·검사. 노드와 gtest(config/mission.yaml 검사)가 같이 쓴다.
#pragma once

#include <string>
#include <vector>

#include <rclcpp/node.hpp>

#include "recycle_mission/class_params.hpp"
#include "recycle_mission/mission_logic.hpp"

namespace recycle_mission
{

// stations 모드: 지도에 고정된 받침대 (발제 경기장 공간 1·2·3)
struct StationParams
{
  std::string name;                  // region_item_detector 의 영역 이름과 같아야 함 (예: Space1)
  std::vector<double> observe_pose;  // [x, y, yaw] (map) 받침대를 보는 자세
  std::vector<double> stand;         // [cx, cy, grasp_heading_rad] (map) 받침대 중심과 기본 파지 방향
  std::vector<double> headings;      // 파지 때 쓸 수 있는 로봇 방향들 (벽에 막히지 않는 면). 비면 stand[2] 하나
};

struct MissionParams
{
  // search = 방 안을 돌며 찾기, stations = 지도에 고정된 받침대를 차례로 방문 (발제 경기장)
  std::string mode = "search";
  std::string map_frame = "map";
  std::vector<StationParams> stations;
  double stand_half_m = 0.1025;
  double wheel_clear_m = 0.183;      // 받침대 가까운 면이 base_footprint y 로 이만큼 이상 (바퀴 0.153 + 여유)
  double grasp_y_min_m = 0.26;       // 물체를 둘 y (팔 쪽) 최소
  double grasp_reach_y_m = 0.345;    // end_effector_link 가 갈 수 있는 y 최대 (파지 깊이 포함)
  double grasp_x_m = 0.0;
  // 주기·출력
  double control_rate_hz = 20.0;
  bool publish_heartbeat = true;
  double heartbeat_rate_hz = 10.0;
  int stop_repeat = 5;
  std::string odom_frame = "odom";
  std::string base_frame = "base_footprint";

  // 이동
  GoToParams go;
  double odom_timeout_s = 0.5;
  double segment_timeout_s = 60.0;
  bool require_scan = true;
  double scan_timeout_s = 0.5;
  double scan_yaw_offset_rad = 0.0;
  double stop_distance_m = 0.25;
  double front_half_angle_deg = 30.0;
  double final_front_half_angle_deg = 15.0;
  double obstacle_wait_s = 5.0;

  // 탐색
  double search_step_deg = 30.0;
  double search_max_deg = 360.0;
  double search_dwell_s = 1.5;
  double observe_settle_s = 0.3;
  double merge_radius_m = 0.10;
  SelectParams select;

  // 접근·재관측
  double standoff_m = 0.55;
  int reobserve_frames = 10;
  double reobserve_match_radius_m = 0.15;
  double max_position_std_m = 0.02;
  double reobserve_timeout_s = 5.0;
  double final_pre_m = 0.40;
  // 물품을 든 동안 속도 비율 (odom 이동 max_linear·max_angular, Nav2 /speed_limit). 감속·회전 때 물품이 빠지지 않게
  double carry_speed_scale = 0.5;
  std::string speed_limit_topic = "/speed_limit";  // 빈 문자열 = Nav2 에 보내지 않음
  double pick_backout_m = 0.40;  // stations: PICK 뒤 회전 없이 후진하는 거리 (받침대에서 떨어지기). 0 = 안 함
  double final_tolerance_m = 0.03;

  // 팔·수거함
  double arm_task_timeout_s = 60.0;
  double arm_server_wait_s = 2.0;
  std::string bin_frame = "odom";
  bool use_nav2 = false;
  std::string nav2_action = "navigate_to_pose";
  double nav2_timeout_s = 180.0;
  // 멈춘 상태에서 AMCL 강제 갱신 (받침대 관측·수거함 접근·확인 전). AMCL 은 움직여야 갱신되어
  // 바퀴가 헛돈 뒤 23 cm 어긋난 채 멈춰 있었다 (Isaac). 0 = 끔. 서비스가 없으면 건너뜀
  // Nav2 costmap footprint 를 들고 있는지에 따라 바꿔 보낸다 (geometry_msgs/Polygon, base_link 기준 [x0,y0,x1,y1,...]).
  // 늘 넓은(옆 운반) footprint 를 쓰면 빈손일 때도 출입구 모서리에서 현재 위치가 충돌로 판정돼 Nav2 가 출발하지 못했다.
  // footprint_topics 가 비면 끔 (navigation.launch.py 의 기본 footprint 그대로)
  std::vector<std::string> footprint_topics;
  std::vector<double> footprint_empty{-0.205, -0.16, 0.125, -0.16, 0.125, 0.16, -0.205, 0.16};
  std::vector<double> footprint_carry{-0.205, -0.16, 0.125, -0.16, 0.125, 0.22, -0.205, 0.22};
  double relocalize_s = 2.0;
  // 직진 중 stall_s 동안 stall_move_m 도 못 가면 멈춘 것: 목표까지 stall_accept_m 이내면 그 구간 도착으로,
  // 아니면 실패. 받침대 옆 마지막 몇 cm 에서 느린 속도로 멈춰 60 s 시간 초과까지 기다렸다 (Isaac)
  double stall_s = 5.0;
  double stall_move_m = 0.005;
  double stall_accept_m = 0.06;
  double rank_timeout_s = 10.0;  // stations: 받침대 순서를 정할 Nav2 경로 계획 응답 대기 (차례로, 넘으면 직선거리)
  std::string relocalize_service = "/request_nomotion_update";

  // 확인
  int verify_frames = 10;
  int verify_min_hits = 2;  // 이만큼 이상 보이면 "아직 있음"
  double verify_radius_m = 0.12;
  double verify_min_distance_m = 0.5;
  double verify_max_distance_m = 2.0;
  double verify_timeout_s = 5.0;

  // 재시도·기록
  double retry_match_radius_m = 0.15;
  int max_cycles = 0;  // 0 = 무제한
  std::string log_dir = "~/.ros/recycle_logs";

  // VLM 작업 대상 판단 (REOBSERVE 끝에서 1회, recycle_perception_py/vlm_verifier)
  bool use_vlm = false;
  std::string vlm_service = "/recycle/vlm_check";
  double vlm_timeout_s = 60.0;

  // 시작 시 grasp_cell IK 검사
  bool check_grasp_ik = true;
  double keepout_margin_m = 0.02;
  double floor_clearance_m = 0.01;
  double ik_limit_margin_rad = 0.02;
  double grasp_check_tolerance_m = 0.01;

  std::vector<ClassParams> classes;
  const ClassParams * find(const std::string & cls) const;
};

// 모든 파라미터를 선언하고 읽는다. 값이 잘못되면 std::invalid_argument (사유 포함).
MissionParams declare_and_load(rclcpp::Node & node);

}  // namespace recycle_mission
