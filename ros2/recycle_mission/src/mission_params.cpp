#include "recycle_mission/mission_params.hpp"

#include <cmath>
#include <sstream>
#include <stdexcept>

namespace recycle_mission
{

namespace
{
// 이 노드가 허용하는 최대값. Safety Gate 가 최종 제한을 하지만 미션 쪽에서도 막는다.
// 하드웨어 상한 (TurtleBot3 Waffle diff_drive). 실제 속도는 recycle_bringup/config/drive_speed.yaml
constexpr double kHardMaxLinear = 0.26;   // [m/s]
constexpr double kHardMaxAngular = 1.82;  // [rad/s]

constexpr double kDeg = M_PI / 180.0;

void require(bool ok, const std::string & what)
{
  if (!ok) {
    throw std::invalid_argument(what);
  }
}
}  // namespace

const ClassParams * MissionParams::find(const std::string & cls) const
{
  for (const auto & c : classes) {
    if (c.name == cls) {
      return &c;
    }
  }
  return nullptr;
}

MissionParams declare_and_load(rclcpp::Node & n)
{
  MissionParams p;
  auto d = [&n](const std::string & name, auto def) {return n.declare_parameter(name, def);};

  p.control_rate_hz = d("control_rate_hz", p.control_rate_hz);
  p.publish_heartbeat = d("publish_heartbeat", p.publish_heartbeat);
  p.heartbeat_rate_hz = d("heartbeat_rate_hz", p.heartbeat_rate_hz);
  p.stop_repeat = static_cast<int>(d("stop_repeat", static_cast<int64_t>(p.stop_repeat)));
  p.odom_frame = d("odom_frame", p.odom_frame);
  p.base_frame = d("base_frame", p.base_frame);

  auto & g = p.go;
  g.max_linear = d("max_linear_mps", g.max_linear);
  g.max_angular = d("max_angular_rps", g.max_angular);
  g.min_linear = d("min_linear_mps", g.min_linear);
  g.min_angular = d("min_angular_rps", g.min_angular);
  g.k_linear = d("k_linear", g.k_linear);
  g.k_angular = d("k_angular", g.k_angular);
  g.position_tolerance = d("position_tolerance_m", g.position_tolerance);
  g.yaw_tolerance = d("yaw_tolerance_rad", g.yaw_tolerance);
  g.heading_tolerance = d("heading_tolerance_rad", g.heading_tolerance);
  p.odom_timeout_s = d("odom_timeout_s", p.odom_timeout_s);
  p.segment_timeout_s = d("segment_timeout_s", p.segment_timeout_s);
  p.require_scan = d("require_scan", p.require_scan);
  p.scan_timeout_s = d("scan_timeout_s", p.scan_timeout_s);
  p.scan_yaw_offset_rad = d("scan_yaw_offset_rad", p.scan_yaw_offset_rad);
  p.stop_distance_m = d("stop_distance_m", p.stop_distance_m);
  p.front_half_angle_deg = d("front_half_angle_deg", p.front_half_angle_deg);
  p.final_front_half_angle_deg = d("final_front_half_angle_deg", p.final_front_half_angle_deg);
  p.obstacle_wait_s = d("obstacle_wait_s", p.obstacle_wait_s);

  p.search_step_deg = d("search_step_deg", p.search_step_deg);
  p.search_max_deg = d("search_max_deg", p.search_max_deg);
  p.search_dwell_s = d("search_dwell_s", p.search_dwell_s);
  p.observe_settle_s = d("observe_settle_s", p.observe_settle_s);
  p.merge_radius_m = d("merge_radius_m", p.merge_radius_m);
  p.select.min_score = d("min_score", p.select.min_score);
  p.select.min_observations = static_cast<std::size_t>(
    d("min_observations", static_cast<int64_t>(p.select.min_observations)));
  p.select.max_distance = d("max_target_distance_m", p.select.max_distance);
  p.select.max_retries = static_cast<int>(d("max_retries", static_cast<int64_t>(p.select.max_retries)));

  p.standoff_m = d("standoff_m", p.standoff_m);
  p.reobserve_frames = static_cast<int>(d("reobserve_frames", static_cast<int64_t>(p.reobserve_frames)));
  p.reobserve_match_radius_m = d("reobserve_match_radius_m", p.reobserve_match_radius_m);
  p.max_position_std_m = d("max_position_std_m", p.max_position_std_m);
  p.reobserve_timeout_s = d("reobserve_timeout_s", p.reobserve_timeout_s);
  p.final_pre_m = d("final_pre_m", p.final_pre_m);
  p.pick_backout_m = d("pick_backout_m", p.pick_backout_m);
  p.carry_speed_scale = d("carry_speed_scale", p.carry_speed_scale);
  p.speed_limit_topic = d("speed_limit_topic", p.speed_limit_topic);
  p.final_tolerance_m = d("final_tolerance_m", p.final_tolerance_m);

  p.arm_task_timeout_s = d("arm_task_timeout_s", p.arm_task_timeout_s);
  p.arm_server_wait_s = d("arm_server_wait_s", p.arm_server_wait_s);
  p.bin_frame = d("bin_frame", p.bin_frame);
  p.use_nav2 = d("use_nav2", p.use_nav2);
  p.nav2_action = d("nav2_action", p.nav2_action);
  p.nav2_timeout_s = d("nav2_timeout_s", p.nav2_timeout_s);
  p.relocalize_s = d("relocalize_s", p.relocalize_s);
  p.rank_timeout_s = d("rank_timeout_s", p.rank_timeout_s);
  p.stall_s = d("stall_s", p.stall_s);
  p.stall_move_m = d("stall_move_m", p.stall_move_m);
  p.stall_accept_m = d("stall_accept_m", p.stall_accept_m);
  p.footprint_topics = d("footprint_topics", p.footprint_topics);
  p.footprint_empty = d("footprint_empty", p.footprint_empty);
  p.footprint_carry = d("footprint_carry", p.footprint_carry);
  p.relocalize_service = d("relocalize_service", p.relocalize_service);

  p.verify_frames = static_cast<int>(d("verify_frames", static_cast<int64_t>(p.verify_frames)));
  p.verify_min_hits = static_cast<int>(d("verify_min_hits", static_cast<int64_t>(p.verify_min_hits)));
  p.verify_radius_m = d("verify_radius_m", p.verify_radius_m);
  p.verify_min_distance_m = d("verify_min_distance_m", p.verify_min_distance_m);
  p.verify_max_distance_m = d("verify_max_distance_m", p.verify_max_distance_m);
  p.verify_timeout_s = d("verify_timeout_s", p.verify_timeout_s);

  p.retry_match_radius_m = d("retry_match_radius_m", p.retry_match_radius_m);
  p.max_cycles = static_cast<int>(d("max_cycles", static_cast<int64_t>(p.max_cycles)));
  p.log_dir = d("log_dir", p.log_dir);
  p.use_vlm = d("use_vlm", p.use_vlm);
  p.vlm_service = d("vlm_service", p.vlm_service);
  p.vlm_timeout_s = d("vlm_timeout_s", p.vlm_timeout_s);

  p.check_grasp_ik = d("check_grasp_ik", p.check_grasp_ik);
  p.keepout_margin_m = d("keepout_margin_m", p.keepout_margin_m);
  p.floor_clearance_m = d("floor_clearance_m", p.floor_clearance_m);
  p.ik_limit_margin_rad = d("ik_limit_margin_rad", p.ik_limit_margin_rad);
  p.grasp_check_tolerance_m = d("grasp_check_tolerance_m", p.grasp_check_tolerance_m);

  p.mode = d("mode", p.mode);
  require(p.mode == "search" || p.mode == "stations", "mode 는 search 또는 stations");
  p.map_frame = d("map_frame", p.map_frame);
  p.stand_half_m = d("stand_half_m", p.stand_half_m);
  p.wheel_clear_m = d("wheel_clear_m", p.wheel_clear_m);
  p.grasp_y_min_m = d("grasp_y_min_m", p.grasp_y_min_m);
  p.grasp_reach_y_m = d("grasp_reach_y_m", p.grasp_reach_y_m);
  p.grasp_x_m = d("grasp_x_m", p.grasp_x_m);
  for (const auto & name : d("stations", std::vector<std::string>{})) {
    StationParams st;
    st.name = name;
    st.observe_pose = d(name + ".observe_pose", std::vector<double>{});
    st.stand = d(name + ".stand", std::vector<double>{});
    st.headings = d(name + ".grasp_headings", std::vector<double>{});
    require(st.observe_pose.size() == 3 && st.stand.size() == 3,
      name + ".observe_pose [x, y, yaw], .stand [cx, cy, heading] (map) 가 필요");
    p.stations.push_back(st);
  }
  require(p.mode != "stations" || !p.stations.empty(), "mode=stations 인데 stations 가 비어 있음");

  const auto names = d("classes", std::vector<std::string>{"can", "pet", "carton"});
  for (const auto & name : names) {
    ClassParams c;
    c.name = name;
    const auto cell = d(name + ".grasp_cell", std::vector<double>{});
    c.approach_pitch_deg = d(name + ".approach_pitch_deg", c.approach_pitch_deg);
    c.grasp_height_m = d(name + ".grasp_height_m", -1.0);
    c.grasp_width_m = d(name + ".grasp_width_m", c.grasp_width_m);
    c.grasp_inward_m = d(name + ".grasp_inward_m", c.grasp_inward_m);
    c.object_length_m = d(name + ".object_length_m", c.object_length_m);
    c.bin_pose = d(name + ".bin_pose", std::vector<double>{});
    c.place_pose = d(name + ".place_pose", c.place_pose);
    c.grasp_depth_m = d(name + ".grasp_depth_m", c.grasp_depth_m);
    c.grasp_reach_y_m = d(name + ".grasp_reach_y_m", c.grasp_reach_y_m);
    c.bin_region = d(name + ".bin_region", c.bin_region);
    c.bin_verify_pose = d(name + ".bin_verify_pose", std::vector<double>{});
    c.bin_approach_pose = d(name + ".bin_approach_pose", std::vector<double>{});

    require(cell.size() == 2, name + ".grasp_cell 은 [x, y] (base_footprint, m) 이어야 함");
    c.grasp_cell = {cell[0], cell[1]};
    require(c.grasp_height_m > 0.0 && c.grasp_height_m < 0.3, name + ".grasp_height_m 은 (0, 0.3) m");
    require(c.approach_pitch_deg >= 0.0 && c.approach_pitch_deg <= 90.0, name + ".approach_pitch_deg 은 [0, 90]");
    require(c.grasp_width_m > 0.0 && c.grasp_width_m < 0.2, name + ".grasp_width_m 은 (0, 0.2) m");
    require(c.grasp_inward_m >= 0.0 && c.grasp_inward_m < 0.15, name + ".grasp_inward_m 은 [0, 0.15) m");
    require(c.object_length_m >= 0.0 && c.object_length_m < 0.4, name + ".object_length_m 은 [0, 0.4) m");
    require(c.bin_pose.empty() || c.bin_pose.size() == 3, name + ".bin_pose 는 비우거나 [x, y, yaw]");
    require(c.bin_approach_pose.empty() || c.bin_approach_pose.size() == 3, name + ".bin_approach_pose 는 비우거나 [x, y, yaw]");
    require(!c.place_pose.empty(), name + ".place_pose 가 비어 있음");
    p.classes.push_back(c);
  }
  p.select.classes = names;

  // 값 범위
  require(!p.classes.empty(), "classes 가 비어 있음");
  require(p.control_rate_hz >= 1.0 && p.control_rate_hz <= 50.0, "control_rate_hz 는 [1, 50]");
  require(p.heartbeat_rate_hz > 0.0 && p.heartbeat_rate_hz <= 50.0, "heartbeat_rate_hz 는 (0, 50]");
  require(p.stop_repeat >= 1, "stop_repeat >= 1");
  std::ostringstream lin, ang;
  lin << "max_linear_mps 는 (0, " << kHardMaxLinear << "]";
  ang << "max_angular_rps 는 (0, " << kHardMaxAngular << "]";
  require(g.max_linear > 0.0 && g.max_linear <= kHardMaxLinear, lin.str());
  require(g.max_angular > 0.0 && g.max_angular <= kHardMaxAngular, ang.str());
  require(g.min_linear >= 0.0 && g.min_linear <= g.max_linear, "min_linear_mps 는 [0, max_linear_mps]");
  require(g.min_angular >= 0.0 && g.min_angular <= g.max_angular, "min_angular_rps 는 [0, max_angular_rps]");
  require(g.position_tolerance > 0.0 && g.yaw_tolerance > 0.0, "허용오차는 양수");
  require(g.heading_tolerance > g.yaw_tolerance, "heading_tolerance_rad > yaw_tolerance_rad");
  require(p.stop_distance_m > 0.0, "stop_distance_m > 0");
  require(p.front_half_angle_deg > 0.0 && p.final_front_half_angle_deg > 0.0, "전방 섹터 각도 > 0");
  require(p.search_step_deg > 0.0 && p.search_step_deg <= 90.0, "search_step_deg 는 (0, 90]");
  require(p.search_max_deg >= 0.0 && p.search_max_deg <= 360.0, "search_max_deg 는 [0, 360]");
  require(p.merge_radius_m > 0.0, "merge_radius_m > 0");
  require(p.standoff_m >= 0.40, "standoff_m >= 0.40 (D435 는 x >= 0.40 m 부터 봄)");
  require(p.reobserve_frames >= 1 && p.verify_frames >= 1, "프레임 수 >= 1");
  require(p.verify_min_hits >= 1 && p.verify_min_hits <= p.verify_frames, "verify_min_hits 는 [1, verify_frames]");
  require(p.verify_min_distance_m >= 0.40, "verify_min_distance_m >= 0.40");
  require(p.verify_max_distance_m > p.verify_min_distance_m, "verify_max_distance_m > verify_min_distance_m");
  require(p.final_pre_m >= 0.0, "final_pre_m >= 0");
  require(p.pick_backout_m >= 0.0, "pick_backout_m >= 0");
  require(p.carry_speed_scale > 0.0 && p.carry_speed_scale <= 1.0, "carry_speed_scale 는 (0, 1]");
  for (const auto * f : {&p.footprint_empty, &p.footprint_carry}) {
    require(f->size() >= 6 && f->size() % 2 == 0, "footprint_empty/carry 는 [x0, y0, x1, y1, ...] 점 3 개 이상");
  }
  require(p.select.max_retries >= 0 && p.max_cycles >= 0, "max_retries, max_cycles >= 0");
  return p;
}

}  // namespace recycle_mission
