// mission_manager: 분리수거 한 사이클(탐색 → 접근 → 집기 → 수거함 → 놓기 → 확인)을 돌리는 상태기계.
// 모터에 직접 명령하지 않는다. 바퀴는 /cmd_vel (Safety Gate 가 검사), 팔은 /arm_task 액션만 쓴다.
// 타이머 + 비동기 콜백 (단일 스레드 executor). 블로킹 호출 없음.
#include <algorithm>
#include <chrono>
#include <deque>
#include <cmath>
#include <ctime>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_msgs/action/compute_path_to_pose.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/msg/speed_limit.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/empty.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "recycle_interfaces/action/arm_task.hpp"
#include "recycle_interfaces/srv/check_object.hpp"
#include "recycle_interfaces/srv/collect.hpp"
#include "recycle_interfaces/msg/detected_object_array.hpp"
#include "recycle_interfaces/msg/mission_status.hpp"
#include "recycle_kinematics/arm_kinematics.hpp"
#include "recycle_mission/cycle_log.hpp"
#include "recycle_mission/grasp_check.hpp"
#include "recycle_mission/mission_logic.hpp"
#include "recycle_mission/mission_params.hpp"

namespace recycle_mission
{

using ArmTask = recycle_interfaces::action::ArmTask;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using ComputePathToPose = nav2_msgs::action::ComputePathToPose;
using Trigger = std_srvs::srv::Trigger;

constexpr double kDeg = M_PI / 180.0;

class MissionManager : public rclcpp::Node
{
  // 작업 하나: 이 종류를 이 구역들에서 수거 (/mission/collect). 둘 다 비면 전부 수거
  struct Task
  {
    std::vector<std::string> classes;
    std::vector<std::string> stations;
  };

public:
  explicit MissionManager(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("mission_manager", options), steady_(RCL_STEADY_TIME), retries_(0.15), merger_(0.1)
  {
    try {
      p_ = declare_and_load(*this);
    } catch (const std::exception & e) {
      RCLCPP_FATAL(get_logger(), "파라미터 오류: %s", e.what());
      throw;
    }
    retries_ = RetryBook(p_.retry_match_radius_m);
    merger_ = ObservationMerger(p_.merge_radius_m);
    for (const auto & c : p_.classes) {
      if (c.bin_pose.empty()) {
        RCLCPP_WARN(get_logger(), "%s.bin_pose 가 비어 있음 — 이 클래스는 수거함 위치를 측정해 넣기 전까지 매번 실패한다",
          c.name.c_str());
      }
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    hb_pub_ = create_publisher<std_msgs::msg::Empty>("/safety/heartbeat", 10);
    status_pub_ = create_publisher<recycle_interfaces::msg::MissionStatus>("/mission/status", 10);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(*m);});
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
        scan_ = m;
        scan_rx_ = steady_.now();
      });
    objects_sub_ = create_subscription<recycle_interfaces::msg::DetectedObjectArray>(
      "/recycle/objects", 10,
      [this](recycle_interfaces::msg::DetectedObjectArray::ConstSharedPtr m) {on_objects(*m);});
    bin_sub_ = create_subscription<recycle_interfaces::msg::DetectedObjectArray>(
      "/recycle/bin_objects", 10,
      [this](recycle_interfaces::msg::DetectedObjectArray::ConstSharedPtr m) {on_bin_objects(*m);});
    station_state_.assign(p_.stations.size(), 0);
    seen_.assign(p_.stations.size(), std::nullopt);
    desc_sub_ = create_subscription<std_msgs::msg::String>(
      "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
      [this](std_msgs::msg::String::ConstSharedPtr m) {on_robot_description(m->data);});
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/safety/estop", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        if (m->data && state_ != State::IDLE && state_ != State::CONFIG_ERROR) {
          abort_mission("E-stop 수신");
        }
      });

    start_srv_ = create_service<Trigger>(
      "/mission/start", [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr r) {
        r->success = request_task(Task{}, r->message);
      });
    collect_srv_ = create_service<recycle_interfaces::srv::Collect>(
      "/mission/collect", [this](recycle_interfaces::srv::Collect::Request::ConstSharedPtr q,
      recycle_interfaces::srv::Collect::Response::SharedPtr r) {
        r->success = request_task(Task{q->classes, q->stations}, r->message);
      });
    stop_srv_ = create_service<Trigger>(
      "/mission/stop", [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr r) {
        abort_mission("/mission/stop");
        r->success = true;
        r->message = "정지";
      });

    arm_client_ = rclcpp_action::create_client<ArmTask>(this, "/arm_task");
    vlm_client_ = create_client<recycle_interfaces::srv::CheckObject>(p_.vlm_service);
    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, p_.nav2_action);
    path_client_ = rclcpp_action::create_client<ComputePathToPose>(this, "compute_path_to_pose");
    reloc_client_ = create_client<std_srvs::srv::Empty>(p_.relocalize_service);

    using std::chrono::duration;
    control_timer_ = create_wall_timer(duration<double>(1.0 / p_.control_rate_hz), [this] {tick();});
    status_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {publish_status();});
    for (const auto & t : p_.footprint_topics) {
      footprint_pubs_.push_back(create_publisher<geometry_msgs::msg::Polygon>(t, rclcpp::QoS(1).reliable()));
    }
    if (!p_.speed_limit_topic.empty()) {
      speed_limit_pub_ = create_publisher<nav2_msgs::msg::SpeedLimit>(p_.speed_limit_topic, rclcpp::QoS(1).reliable());
    }
    // costmap 구독은 volatile 이라 늦게 뜬 Nav2 도 받도록 주기적으로 다시 보낸다
    footprint_timer_ = create_wall_timer(std::chrono::seconds(2), [this] {publish_footprint();});
    if (p_.publish_heartbeat) {
      hb_timer_ = create_wall_timer(duration<double>(1.0 / p_.heartbeat_rate_hz),
          [this] {hb_pub_->publish(std_msgs::msg::Empty());});
    }
    if (!p_.check_grasp_ik) {
      grasp_checked_ = true;
      RCLCPP_WARN(get_logger(), "check_grasp_ik=false: grasp_cell IK 검사를 건너뜀");
    }
    message_ = grasp_checked_ ? "대기" : "/robot_description 대기 (grasp_cell IK 검사)";
    RCLCPP_INFO(get_logger(), "mission_manager 준비. 선속 ≤ %.2f m/s, 각속 ≤ %.2f rad/s, 제어 %.0f Hz",
      p_.go.max_linear, p_.go.max_angular, p_.control_rate_hz);
  }

private:
  // ---------------- 입력 ----------------
  void on_odom(const nav_msgs::msg::Odometry & m)
  {
    pose_ = Pose2d{m.pose.pose.position.x, m.pose.pose.position.y, tf2::getYaw(m.pose.pose.orientation)};
    odom_rx_ = steady_.now();
  }

  bool odom_fresh() const
  {
    return pose_ && (steady_.now() - odom_rx_).seconds() < p_.odom_timeout_s;
  }

  std::string odom_lost() const
  {
    if (!pose_) {
      return "odom 끊김 (받은 적 없음)";
    }
    char buf[64];
    std::snprintf(buf, sizeof(buf), "odom 끊김 (마지막 수신 %.2f s 전)", (steady_.now() - odom_rx_).seconds());
    return buf;
  }

  void on_objects(const recycle_interfaces::msg::DetectedObjectArray & m)
  {
    std::vector<Observation> frame;
    const std::string src = m.header.frame_id.empty() ? p_.odom_frame : m.header.frame_id;
    std::optional<geometry_msgs::msg::TransformStamped> tf;
    if (src != p_.odom_frame) {
      try {
        tf = tf_buffer_->lookupTransform(p_.odom_frame, src, tf2::TimePointZero);
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "물체 좌표 변환 실패 (%s→%s): %s",
          src.c_str(), p_.odom_frame.c_str(), e.what());
        return;
      }
    }
    for (const auto & o : m.objects) {
      if (stations() && o.source_label != station_) {  // stations: 지금 보는 받침대 위 물체만
        continue;
      }
      geometry_msgs::msg::Point pt = o.position;
      if (tf) {
        tf2::doTransform(o.position, pt, *tf);
      }
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) {
        continue;
      }
      frame.push_back({o.class_name, pt.x, pt.y, pt.z, o.score});
    }
    const bool settled = (now() - observe_since_).seconds() >= p_.observe_settle_s;
    if (!observing_ || !settled) {
      return;
    }
    if (state_ == State::SEARCH) {
      for (const auto & o : frame) {
        merger_.add(o);
      }
    } else if (state_ == State::REOBSERVE) {
      ++frames_seen_;
      if (auto hit = nearest_match(frame, target_.cls, target_.p, p_.reobserve_match_radius_m)) {
        reobs_.push_back(*hit);
      }
    } else if (state_ == State::VERIFY) {
      ++frames_seen_;
      if (nearest_match(frame, target_.cls, target_.p, p_.verify_radius_m)) {
        ++verify_hits_;
      }
    }
  }

  void start_observing()
  {
    observing_ = true;
    observe_since_ = now();
    frames_seen_ = 0;
  }

  void on_robot_description(const std::string & xml)
  {
    if (!p_.check_grasp_ik) {
      return;
    }
    if (state_ != State::IDLE && state_ != State::DONE && state_ != State::CONFIG_ERROR) {
      RCLCPP_WARN(get_logger(), "실행 중 받은 /robot_description 은 무시 (IDLE/DONE 에서만 다시 검사)");
      return;
    }
    std::vector<std::string> errors;
    try {
      const auto model = recycle_kinematics::RobotModel::from_urdf_string(xml);
      const recycle_kinematics::ArmKinematics arm(model, p_.base_frame);
      const recycle_kinematics::KeepOut keep(model, {"base_link", "camera_link"}, p_.keepout_margin_m, p_.base_frame);
      j1x_ = model.fk(p_.base_frame, "link2").translation().x();  // joint1 회전축 위치
      GraspCheckParams gp;
      gp.floor_clearance = p_.floor_clearance_m;
      gp.limit_margin = p_.ik_limit_margin_rad;
      gp.tolerance = p_.grasp_check_tolerance_m;
      for (const auto & c : p_.classes) {
        const std::string r = check_class_grasp(arm, keep, c, j1x_, gp);
        if (!r.empty()) {
          errors.push_back(c.name + ": " + r);
        }
      }
    } catch (const std::exception & e) {
      errors.push_back(std::string("URDF 처리 실패: ") + e.what());
    }
    if (errors.empty()) {
      grasp_checked_ = true;
      if (state_ == State::CONFIG_ERROR) {
        state_ = State::IDLE;
      }
      message_ = "grasp_cell IK 검사 통과";
      RCLCPP_INFO(get_logger(), "grasp_cell IK·KeepOut 검사 통과 (%zu 클래스, ±%.3f m)", p_.classes.size(),
        p_.grasp_check_tolerance_m);
    } else {
      grasp_checked_ = false;
      state_ = State::CONFIG_ERROR;
      std::string all;
      for (const auto & e : errors) {
        all += (all.empty() ? "" : "; ") + e;
      }
      message_ = "grasp_cell 파라미터 오류: " + all;
      RCLCPP_FATAL(get_logger(), "%s — config/mission.yaml 의 grasp_cell/grasp_height_m/approach_pitch_deg 를 고칠 것. "
        "/mission/start 를 거부한다.", message_.c_str());
    }
    publish_status();
  }

  // ---------------- 서비스 ----------------
  // 작업 요청 (/mission/start = 빈 Task, /mission/collect). 실행 중이면 대기열에 넣고 지금 작업 뒤에 한다.
  bool request_task(const Task & t, std::string & msg)
  {
    for (const auto & c : t.classes) {
      if (p_.find(c) == nullptr) {
        msg = "모르는 종류: " + c + " (mission.yaml classes)";
        RCLCPP_WARN(get_logger(), "작업 거부: %s", msg.c_str());
        return false;
      }
    }
    for (const auto & n : t.stations) {
      if (std::none_of(p_.stations.begin(), p_.stations.end(), [&](const StationParams & st) {return st.name == n;})) {
        msg = "모르는 구역: " + n + " (mission.yaml stations)";
        RCLCPP_WARN(get_logger(), "작업 거부: %s", msg.c_str());
        return false;
      }
    }
    if (state_ != State::IDLE && state_ != State::DONE && state_ != State::CONFIG_ERROR) {
      queue_.push_back(t);
      msg = "대기 " + std::to_string(queue_.size()) + "번째 (" + describe(t) + ") — 지금 작업(" + describe(task_) +
        ") 이 끝나면 시작";
      RCLCPP_INFO(get_logger(), "%s", msg.c_str());
      return true;
    }
    return start_mission(t, msg);
  }

  static std::string join(const std::vector<std::string> & v, const std::string & empty)
  {
    std::string out;
    for (const auto & x : v) {
      out += (out.empty() ? "" : ",") + x;
    }
    return out.empty() ? empty : out;
  }

  static std::string describe(const Task & t)
  {
    return join(t.classes, "전부") + " @ " + join(t.stations, "모든 구역");
  }

  // 작업 시작. 성공 여부를 돌려주고 msg 에 사유
  bool start_mission(const Task & task, std::string & msg)
  {
    const std::string why = [&]() -> std::string {
        if (state_ == State::CONFIG_ERROR) {return message_;}
        if (!grasp_checked_) {return "/robot_description 을 아직 받지 못해 grasp_cell 검사 전";}
        if (state_ != State::IDLE && state_ != State::DONE) {return std::string("이미 실행 중: ") + to_string(state_);}
        if (!odom_fresh()) {return "/odom 없음";}
        if (!arm_client_->action_server_is_ready()) {return "/arm_task 액션 서버 없음";}
        if (p_.require_scan && !scan_fresh()) {return "/scan 없음 (require_scan=true)";}
        return "";
      }();
    if (!why.empty()) {
      RCLCPP_WARN(get_logger(), "시작 거부: %s", why.c_str());
      msg = why;
      return false;
    }
    open_log();
    clear_pending();
    cycle_ = succeeded_ = failed_ = 0;
    retries_.clear();
    task_ = task;
    only_ = task.classes;
    set_picked(false);
    // 작업마다 받침대 기록을 새로 (앞 작업에서 "대상 아님" 으로 넘어간 곳도 다시 간다). 지정 구역 밖은 3
    for (size_t i = 0; i < p_.stations.size(); ++i) {
      const bool in = task.stations.empty() ||
        std::find(task.stations.begin(), task.stations.end(), p_.stations[i].name) != task.stations.end();
      station_state_[i] = in ? 0 : 3;
      // 앞 작업에서 이 받침대를 봤고 요청 종류가 없었다면 다시 가지 않는다 (물품은 로봇만 옮긴다)
      if (in && !task.classes.empty() && seen_[i] && !seen_has(i, task.classes)) {
        station_state_[i] = 1;
        RCLCPP_INFO(get_logger(), "%s: 앞서 본 내용 [%s] 에 요청 종류 없음 → 가지 않음", p_.stations[i].name.c_str(),
          join(*seen_[i]).c_str());
      }
    }
    const std::string what = describe(task);
    msg = "시작 (수거 대상: " + what + "). 기록: " + (log_.is_open() ? log_.path() : std::string("(기록 실패)"));
    RCLCPP_INFO(get_logger(), "%s", msg.c_str());
    transition(State::SEARCH, "시작 (" + what + ")");
    publish_footprint();  // 빈손 footprint 로 시작
    return true;
  }

  // 받침대 기억 (이 노드가 뜬 동안). 관측 때 본 종류 목록, 수거하면 하나 뺀다
  bool seen_has(size_t i, const std::vector<std::string> & classes) const
  {
    if (!seen_[i]) {
      return false;
    }
    for (const auto & c : *seen_[i]) {
      if (std::find(classes.begin(), classes.end(), c) != classes.end()) {
        return true;
      }
    }
    return false;
  }

  static std::string join(const std::vector<std::string> & v)
  {
    std::string out;
    for (const auto & x : v) {
      out += (out.empty() ? "" : ",") + x;
    }
    return out.empty() ? "비어 있음" : out;
  }

  void remember_station(size_t i, const std::vector<Cluster> & cs)
  {
    const SelectParams sp = p_.select;  // 종류 필터 없이, 잡음만 거른다
    std::vector<std::string> cls;
    for (const auto & c : cs) {
      if (c.n >= sp.min_observations && c.mean_score() >= sp.min_score) {
        cls.push_back(c.cls);
      }
    }
    seen_[i] = cls;
  }

  // 이번 미션의 선택 조건 (대상 지정 수거면 그 종류만)
  SelectParams select_params() const
  {
    SelectParams s = p_.select;
    if (!only_.empty()) {
      s.classes = only_;
    }
    return s;
  }

  void open_log()
  {
    log_ = JsonlWriter();
    const std::time_t t = std::time(nullptr);
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&t));
    const std::string path = expand_user(p_.log_dir) + "/mission_" + stamp + ".jsonl";
    if (!log_.open(path)) {
      RCLCPP_ERROR(get_logger(), "기록 파일을 열 수 없음: %s", log_.error().c_str());
    }
  }

  // 이전 미션 단계가 남긴 완료 표시 (정지 직후 다시 시작하면 새 미션의 첫 tick 이 이것을 소비한다)
  void clear_pending()
  {
    pending_ok_.clear();
    pending_fail_.clear();
    pending_search_done_ = false;
    nav_result_.reset();
  }

  // 정지·E-stop: 바퀴 0, 진행 중 액션 취소, IDLE.
  void abort_mission(const std::string & why)
  {
    motion_.clear();
    request_stop();
    cancel_arm();
    cancel_nav();
    if (!queue_.empty()) {
      RCLCPP_WARN(get_logger(), "대기 작업 %zu 개도 취소", queue_.size());
      queue_.clear();
    }
    pending_next_ = false;
    clear_pending();
    if (state_ == State::IDLE || state_ == State::CONFIG_ERROR) {
      return;
    }
    RCLCPP_WARN(get_logger(), "미션 중단 (%s) — %s 에서", why.c_str(), to_string(state_));
    close_stage("cancel", why);
    if (cycle_open_) {
      finish_cycle(false, why);
    }
    write_mission_end(why);
    state_ = State::IDLE;
    message_ = "중단: " + why;
    publish_status();
  }

  // ---------------- 출력 ----------------
  void send_cmd(double v, double w)
  {
    geometry_msgs::msg::TwistStamped m;
    m.header.stamp = now();
    m.header.frame_id = p_.base_frame;
    m.twist.linear.x = v;
    m.twist.angular.z = w;
    cmd_pub_->publish(m);
    if (v != 0.0 || w != 0.0) {
      stop_left_ = 0;
    }
  }

  void request_stop() { stop_left_ = p_.stop_repeat; }

  void publish_status()
  {
    recycle_interfaces::msg::MissionStatus s;
    s.header.stamp = now();
    s.state = to_string(state_);
    s.target_class = target_valid_ ? target_.cls : "";
    s.cycle = cycle_;
    s.succeeded = succeeded_;
    s.failed = failed_;
    s.message = message_;
    status_pub_->publish(s);
  }

  // ---------------- 상태 전이 ----------------
  void transition(State next, const std::string & why)
  {
    const State prev = state_;
    state_ = next;
    state_since_ = now();
    sub_ = 0;
    observing_ = false;
    pending_fail_.clear();
    message_ = why;
    RCLCPP_INFO(get_logger(), "%s → %s (%s)", to_string(prev), to_string(next), why.c_str());
    if (next == State::IDLE && !queue_.empty()) {  // 실패로 멈추면 대기 작업이 나중에 저절로 시작하지 않게
      RCLCPP_WARN(get_logger(), "실패로 정지 — 대기 작업 %zu 개 취소", queue_.size());
      queue_.clear();
      pending_next_ = false;
    }
    if (next != State::IDLE && next != State::DONE && next != State::CONFIG_ERROR) {
      stage_ = StageRecord{to_string(next), now().seconds(), 0.0, "", ""};
      stage_open_ = true;
    }
    switch (next) {
      case State::SEARCH: enter_search(); break;
      case State::STANDOFF: enter_standoff(); break;
      case State::REOBSERVE: reobs_.clear(); vlm_pending_.reset(); request_stop(); break;
      case State::FINAL_MOVE: enter_final_move(); break;
      case State::PICK: enter_pick(); break;
      case State::TO_BIN: enter_to_bin(); break;
      case State::PLACE: enter_place(); break;
      case State::VERIFY: enter_verify(); break;
      case State::RECOVER: enter_recover(); break;
      case State::DONE:
        request_stop();
        write_mission_end("목표 없음 또는 사이클 한도");
        pending_next_ = !queue_.empty();  // 다음 tick 에서 대기 작업 시작
        break;
      default: break;
    }
    publish_status();
  }

  void close_stage(const std::string & result, const std::string & reason)
  {
    if (!stage_open_) {
      return;
    }
    stage_.end = now().seconds();
    stage_.result = result;
    stage_.reason = reason;
    record_.stages.push_back(stage_);
    stage_open_ = false;
  }

  // 현재 단계 끝. 다음 상태를 정하고 사이클 기록·재시도 처리.
  void finish(bool ok, const std::string & reason, bool target_found = true)
  {
    if (state_ == State::IDLE || state_ == State::DONE || state_ == State::CONFIG_ERROR) {
      return;
    }
    motion_.clear();
    request_stop();
    const State cur = state_;
    close_stage(ok ? "ok" : "fail", reason);
    if (!ok) {
      RCLCPP_WARN(get_logger(), "%s 실패: %s", to_string(cur), reason.c_str());
      if (cur != State::RECOVER) {
        fail_reason_ = std::string(to_string(cur)) + ": " + reason;
        if (target_valid_) {
          const int n = retries_.record_failure(target_.cls, target_.p);
          if (n > (1 << 19)) {  // retries_.exclude 로 이미 제외됨
            RCLCPP_WARN(get_logger(), "%s (%.2f, %.2f) 제외 (재시도해도 같은 이유)", target_.cls.c_str(), target_.p.x,
              target_.p.y);
          } else if (n > p_.select.max_retries) {
            RCLCPP_WARN(get_logger(), "%s (%.2f, %.2f) %d 회 실패 → 이번 미션에서 제외", target_.cls.c_str(),
              target_.p.x, target_.p.y, n);
          }
        }
      }
    }
    const bool limit = p_.max_cycles > 0 && cycle_ >= static_cast<unsigned>(p_.max_cycles);
    const State next = next_state(cur, ok, target_found, limit);
    if (cur == State::VERIFY && ok) {
      finish_cycle(true, "");
    }
    if (cur == State::RECOVER) {
      if (cycle_open_) {
        finish_cycle(false, fail_reason_ + (ok ? "" : " / RECOVER: " + reason));
      }
      if (!ok) {
        write_mission_end("RECOVER 실패: " + reason);
      }
    }
    transition(next, ok ? std::string(to_string(cur)) + " 완료" : reason);
  }

  void begin_cycle(const Cluster & c)
  {
    ++cycle_;
    target_ = Target{c.cls, c.mean(), c.mean_z()};
    target_valid_ = true;
    cycle_open_ = true;
    // SEARCH 단계 기록은 record_ 에 이미 쌓여 있다 (enter_search 에서 초기화)
    record_.cycle = cycle_;
    record_.cls = c.cls;
    record_.frame = p_.odom_frame;
    record_.attempt = retries_.failures(c.cls, c.mean()) + 1;
  }

  void finish_cycle(bool success, const std::string & reason)
  {
    record_.end = now().seconds();
    record_.success = success;
    record_.reason = reason;
    record_.x = target_.p.x;
    record_.y = target_.p.y;
    record_.z = target_.z;
    log_.write_line(to_json(record_));
    success ? ++succeeded_ : ++failed_;
    cycle_open_ = false;
    RCLCPP_INFO(get_logger(), "사이클 %u %s (%s) %.1f s %s", cycle_, success ? "성공" : "실패", record_.cls.c_str(),
      record_.end - record_.start, reason.c_str());
  }

  void write_mission_end(const std::string & why)
  {
    std::ostringstream o;
    o << "{\"type\":\"mission_end\",\"t\":" << std::fixed << now().seconds() << ",\"cycles\":" << cycle_
      << ",\"succeeded\":" << succeeded_ << ",\"failed\":" << failed_ << ",\"reason\":\"" << json_escape(why)
      << "\"}";
    log_.write_line(o.str());
  }

  // ---------------- 주기 ----------------
  void tick()
  {
    if (pending_next_ && state_ == State::DONE) {
      pending_next_ = false;
      while (!queue_.empty()) {
        const Task t = queue_.front();
        queue_.pop_front();
        std::string msg;
        if (start_mission(t, msg)) {
          break;
        }
        RCLCPP_WARN(get_logger(), "대기 작업 (%s) 시작 실패: %s", describe(t).c_str(), msg.c_str());
      }
    }
    if (!pending_fail_.empty()) {
      const std::string why = pending_fail_;
      pending_fail_.clear();
      finish(false, why);
    } else if (!pending_ok_.empty()) {
      const std::string why = pending_ok_;
      pending_ok_.clear();
      finish(true, why);
    }
    switch (state_) {
      case State::SEARCH: tick_search(); break;
      case State::STANDOFF: tick_move_state(); break;
      case State::REOBSERVE: tick_reobserve(); break;
      case State::FINAL_MOVE: tick_final_move(); break;
      case State::PICK:
      case State::PLACE: tick_arm("팔 작업"); break;
      case State::TO_BIN: tick_to_bin(); break;
      case State::VERIFY: tick_verify(); break;
      case State::RECOVER: tick_recover(); break;
      default: break;
    }
    if (stop_left_ > 0) {
      send_cmd(0.0, 0.0);
      --stop_left_;
    }
  }

  double in_state() const { return (now() - state_since_).seconds(); }
  // 지금 Nav2 목표를 보낸 뒤 지난 시간. 상태 시간(in_state)으로 재면 SEARCH 에서 받침대를 여럿 건너뛸 때
  // 앞 받침대들의 시간이 쌓여 다음 목표가 곧바로 "시간 초과" 가 됐다.
  double nav_elapsed() const { return (now() - nav_sent_).seconds(); }

  // ---------------- 이동 ----------------
  struct Segment
  {
    Pose2d goal;
    bool rotate_only = false;
    double front_half_angle = 0.5;
    bool reverse = false;  // 회전 없이 후진 (reverse_step). 장애물은 뒤쪽 섹터로 본다
  };
  struct Motion
  {
    std::vector<Segment> segs;
    std::size_t i = 0;
    GoToPhase phase = GoToPhase::ROTATE_TO_PATH;
    rclcpp::Time seg_since;
    std::optional<rclcpp::Time> blocked_since;
    std::optional<std::pair<Vec2, rclcpp::Time>> stall_ref;  // 멈춤 감지 기준 (위치, 시각)
    bool active() const { return i < segs.size(); }
    void clear() { segs.clear(); i = 0; blocked_since.reset(); stall_ref.reset(); }
  } motion_;

  enum class MoveResult { RUNNING, DONE, FAILED };

  void start_motion(std::vector<Segment> segs)
  {
    motion_.clear();
    motion_.segs = std::move(segs);
    begin_segment();
  }

  void begin_segment()
  {
    if (!motion_.active()) {
      return;
    }
    const Segment & seg = motion_.segs[motion_.i];
    motion_.phase = seg.rotate_only || seg.reverse ? GoToPhase::ROTATE_FINAL : GoToPhase::ROTATE_TO_PATH;
    motion_.seg_since = now();
    motion_.blocked_since.reset();
    motion_.stall_ref.reset();
  }

  bool scan_fresh() const { return scan_ && (steady_.now() - scan_rx_).seconds() < p_.scan_timeout_s; }

  MoveResult tick_motion(std::string & why)
  {
    if (!motion_.active()) {
      return MoveResult::DONE;
    }
    if (!odom_fresh()) {
      why = odom_lost();
      return MoveResult::FAILED;
    }
    if ((now() - motion_.seg_since).seconds() > p_.segment_timeout_s) {
      why = "이동 시간 초과 (구간 " + std::to_string(motion_.i + 1) + ")";
      const Pose2d & g = motion_.segs[motion_.i].goal;
      RCLCPP_WARN(get_logger(), "%s: 단계 %s, 남은 거리 %.3f m, 목표 방향 오차 %.3f rad, 현재 (%.3f, %.3f, %.3f) "
        "목표 (%.3f, %.3f, %.3f) odom", why.c_str(), to_string(motion_.phase),
        std::hypot(g.x - pose_->x, g.y - pose_->y), wrap_angle(g.yaw - pose_->yaw), pose_->x, pose_->y, pose_->yaw,
        g.x, g.y, g.yaw);
      return MoveResult::FAILED;
    }
    const Segment & seg = motion_.segs[motion_.i];
    const GoToParams go = motion_params();
    const GoToStep st = seg.reverse ? reverse_step(*pose_, seg.goal, go) :
      goto_step(motion_.phase, *pose_, seg.goal, go);
    if (st.driving()) {
      double front = std::numeric_limits<double>::infinity();
      if (scan_fresh()) {  // 진행 방향 섹터 (후진이면 뒤쪽)
        front = sector_min_range(scan_->ranges, scan_->angle_min, scan_->angle_increment, scan_->range_min,
            scan_->range_max, seg.front_half_angle, p_.scan_yaw_offset_rad + (seg.reverse ? M_PI : 0.0));
      } else if (p_.require_scan) {
        why = "/scan 끊김";
        return MoveResult::FAILED;
      }
      if (front < p_.stop_distance_m) {
        request_stop();
        if (!motion_.blocked_since) {
          motion_.blocked_since = now();
          RCLCPP_WARN(get_logger(), "전방 장애물 %.2f m — 정지 후 대기", front);
        } else if ((now() - *motion_.blocked_since).seconds() > p_.obstacle_wait_s) {
          char buf[64];
          std::snprintf(buf, sizeof(buf), "전방 장애물 %.2f m (%.0f s 대기)", front, p_.obstacle_wait_s);
          why = buf;
          return MoveResult::FAILED;
        }
        return MoveResult::RUNNING;
      }
      motion_.blocked_since.reset();
      // 멈춤 감지: 직진 명령 중인데 stall_s 동안 거의 못 감
      const Vec2 here = position(*pose_);
      if (!motion_.stall_ref || distance(here, motion_.stall_ref->first) > p_.stall_move_m) {
        motion_.stall_ref = std::make_pair(here, now());
      } else if ((now() - motion_.stall_ref->second).seconds() > p_.stall_s) {
        const double left = distance(here, position(seg.goal));
        motion_.stall_ref.reset();
        if (left > p_.stall_accept_m) {
          char buf[96];
          std::snprintf(buf, sizeof(buf), "막혀 멈춤 (구간 %zu, 남은 거리 %.3f m)", motion_.i + 1, left);
          why = buf;
          return MoveResult::FAILED;
        }
        RCLCPP_WARN(get_logger(), "구간 %zu: 목표 %.3f m 앞에서 멈춤 — 도착으로 보고 다음으로", motion_.i + 1, left);
        ++motion_.i;
        if (!motion_.active()) {
          request_stop();
          return MoveResult::DONE;
        }
        begin_segment();
        return MoveResult::RUNNING;
      }
    } else {
      motion_.stall_ref.reset();
    }
    motion_.phase = st.phase;
    if (st.phase == GoToPhase::DONE) {
      ++motion_.i;
      if (!motion_.active()) {
        request_stop();
        return MoveResult::DONE;
      }
      begin_segment();
      return MoveResult::RUNNING;
    }
    send_cmd(st.cmd.v, st.cmd.w);
    return MoveResult::RUNNING;
  }

  void tick_move_state()
  {
    std::string why;
    switch (tick_motion(why)) {
      case MoveResult::DONE: finish(true, ""); break;
      case MoveResult::FAILED: finish(false, why); break;
      default: break;
    }
  }

  // ---------------- SEARCH ----------------
  void enter_search()
  {
    merger_.clear();
    target_valid_ = false;
    cycle_open_ = false;
    record_ = CycleRecord{};
    record_.start = stage_.start;
    record_.stages.clear();
    if (stations()) {
      request_stop();
      start_station();
      return;
    }
    search_index_ = 0;
    const double step = p_.search_step_deg;
    search_positions_ = p_.search_max_deg >= 360.0 - 1e-6 ?
      static_cast<int>(std::ceil(360.0 / step - 1e-9)) :
      static_cast<int>(std::floor(p_.search_max_deg / step + 1e-9)) + 1;
    request_stop();
    start_observing();
    sub_ = 0;  // 0 = 멈춰서 관측, 1 = 회전
  }

  void tick_search()
  {
    if (!odom_fresh()) {
      finish(false, odom_lost());
      return;
    }
    if (stations()) {
      tick_station_search();
      return;
    }
    if (sub_ == 0) {
      if ((now() - observe_since_).seconds() < p_.search_dwell_s) {
        return;
      }
      observing_ = false;
      if (search_index_ + 1 >= search_positions_) {
        select_and_finish();
        return;
      }
      Pose2d g = *pose_;
      g.yaw = wrap_angle(g.yaw + p_.search_step_deg * kDeg);
      start_motion({Segment{g, true, 0.0}});
      sub_ = 1;
      return;
    }
    std::string why;
    switch (tick_motion(why)) {
      case MoveResult::DONE:
        ++search_index_;
        sub_ = 0;
        start_observing();
        break;
      case MoveResult::FAILED: finish(false, why); break;
      default: break;
    }
  }

  void select_and_finish()
  {
    const auto & cs = merger_.clusters();
    const auto idx = select_target(cs, *pose_, select_params(), retries_);
    std::ostringstream o;
    o << "후보 " << cs.size() << " 묶음";
    if (!idx) {
      o << ", 조건 통과 없음";
      finish(true, o.str(), false);
      return;
    }
    const Cluster & c = cs[*idx];
    begin_cycle(c);
    char buf[160];
    std::snprintf(buf, sizeof(buf), ", 선택 %s (%.3f, %.3f) n=%zu score=%.2f std=%.3f 시도 %d", c.cls.c_str(),
      c.mean().x, c.mean().y, c.n, c.mean_score(), c.std_xy(), record_.attempt);
    o << buf;
    const ClassParams * cp = p_.find(c.cls);
    if (cp == nullptr) {
      finish(false, "클래스 파라미터 없음: " + c.cls);
    } else if (cp->bin_pose.empty()) {
      // 집은 뒤 놓을 곳이 없으면 위험하므로 움직이기 전에 실패시킨다
      finish(false, c.cls + ".bin_pose 가 비어 있음 — config/mission.yaml 에 수거함 위치 [x, y, yaw] 를 측정해 넣을 것");
    } else {
      RCLCPP_INFO(get_logger(), "%s", o.str().c_str());
      finish(true, o.str());
    }
  }

  // ---------------- STANDOFF ----------------
  void enter_standoff()
  {
    if (stations()) {  // 이미 받침대 관측 자세에 있다
      pending_ok_ = "관측 자세 (" + station_ + ")";
      return;
    }
    if (!odom_fresh()) {
      pending_fail_ = odom_lost();
      return;
    }
    const Pose2d g = standoff_pose(*pose_, target_.p, p_.standoff_m);
    start_motion({Segment{g, false, p_.front_half_angle_deg * kDeg}});
  }

  // ---------------- REOBSERVE ----------------
  void tick_reobserve()
  {
    if (!observing_) {
      start_observing();
    }
    if (static_cast<int>(reobs_.size()) >= p_.reobserve_frames) {
      const auto ms = mean_std(reobs_);
      char buf[160];
      std::snprintf(buf, sizeof(buf), "평균 (%.3f, %.3f) std %.3f m (%d/%d 프레임)", ms->mean.x, ms->mean.y, ms->std,
        static_cast<int>(reobs_.size()), frames_seen_);
      if (ms->std > p_.max_position_std_m) {
        finish(false, std::string("위치 흔들림 큼: ") + buf);
        return;
      }
      target_.p = ms->mean;
      target_.z = ms->z;
      if (!p_.use_vlm) {
        finish(true, buf);
        return;
      }
      tick_vlm(buf);
      return;
    }
    if (in_state() > p_.reobserve_timeout_s) {
      finish(false, "재관측 프레임 부족 " + std::to_string(reobs_.size()) + "/" + std::to_string(p_.reobserve_frames) +
        " (받은 메시지 " + std::to_string(frames_seen_) + ")");
    }
  }

  // VLM 작업 대상 판단: 재관측으로 위치가 확정된 뒤 1회. 거부되면 이번 미션에서 제외한다.
  void tick_vlm(const std::string & position_note)
  {
    using CheckObject = recycle_interfaces::srv::CheckObject;
    if (!vlm_pending_) {
      if (!vlm_client_->service_is_ready()) {
        finish(false, "VLM 서비스 없음 (" + p_.vlm_service + ")");
        return;
      }
      auto req = std::make_shared<CheckObject::Request>();
      req->class_name = target_.cls;
      req->position.header.frame_id = p_.odom_frame;
      req->position.point.x = target_.p.x;
      req->position.point.y = target_.p.y;
      req->position.point.z = target_.z;
      auto sent = vlm_client_->async_send_request(req);
      vlm_request_id_ = sent.request_id;
      vlm_pending_ = sent.future.share();
      vlm_since_ = steady_.now();
      message_ = "VLM 판단 중";
      return;
    }
    if (vlm_pending_->wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      if ((steady_.now() - vlm_since_).seconds() > p_.vlm_timeout_s) {
        vlm_client_->remove_pending_request(vlm_request_id_);
        vlm_pending_.reset();
        finish(false, "VLM 응답 시간 초과");
      }
      return;
    }
    const auto res = vlm_pending_->get();
    vlm_pending_.reset();
    char note[160];
    std::snprintf(note, sizeof(note), " / VLM: %s (%.1f s)", res->answer.c_str(), res->latency_s);
    // 대상 지정 수거에서는 VLM 답이 요청 종류와 같아야 집는다 (vlm_verifier enforce 설정과 무관)
    const bool allowed = vlm_allows(res->accepted, res->answer, target_.cls, only_);
    RCLCPP_INFO(get_logger(), "VLM 판단 %s: 요청 %s, 답 %s, 원출력 %s", allowed ? "통과" : "거부",
      target_.cls.c_str(), res->answer.c_str(), res->raw_output.c_str());
    if (!allowed) {
      if (res->answer == "error") {  // 판단을 못 함 (영상·TF·Ollama 문제) → 일반 실패, 재시도 가능
        finish(false, "VLM 판단 불가: " + res->message);
        return;
      }
      retries_.exclude(target_.cls, target_.p);
      if (!only_.empty()) {
        // 대상 지정 수거: 요청한 물건이라는 확인이 안 되면 집지도, 다른 받침대로 가지도 않고 멈춰 다시 묻는다
        const std::string ask = "확인 실패: 요청 " + target_.cls + ", VLM 답 " + res->answer + " (" + station_ +
          ") — 집지 않고 정지. 다시 지시해 주세요";
        RCLCPP_WARN(get_logger(), "%s", ask.c_str());
        abort_mission(ask);
        message_ = ask;
        publish_status();
        return;
      }
      finish(false, "VLM 판단 거부 (" + res->message + ")" + note);
      return;
    }
    finish(true, position_note + note);
  }

  // ---------------- FINAL_MOVE ----------------
  void enter_final_move()
  {
    if (!odom_fresh()) {
      pending_fail_ = odom_lost();
      return;
    }
    const ClassParams & cp = *p_.find(target_.cls);
    Pose2d g = grasp_pose(*pose_, target_.p, cp.grasp_cell);
    final_cell_ = cp.grasp_cell;
    if (stations()) {  // 받침대가 로봇 왼쪽, 물체가 팔이 닿는 y 에 (받침대 가까운 면이 바퀴 밖)
      const StationParams * st = current_station();
      const auto map_odom = to_odom(Pose2d{0, 0, 0});
      if (!map_odom) {
        pending_fail_ = "map→odom TF 없음 (Nav2/AMCL)";
        return;
      }
      // 쓸 수 있는 면을 순서대로 (첫 번째 = 태그 면 = 관측 자세 쪽, 가장 트여 있음). 닿는 첫 면을 쓴다.
      // 가장 가까운 면을 고르면 벽과 받침대 사이 좁은 구석이 걸려 Nav2 가 끼었다 (Isaac).
      std::vector<double> headings = st->headings;
      if (headings.empty()) {
        headings.push_back(st->stand[2]);
      }
      const double reach = cp.grasp_reach_y_m > 0.0 ? cp.grasp_reach_y_m : p_.grasp_reach_y_m;
      std::optional<StationGrasp> best;
      double best_heading_map = 0.0;
      std::string why;
      for (const double h : headings) {
        const auto stand = to_odom(Pose2d{st->stand[0], st->stand[1], h});
        std::string w;
        const auto sg = station_grasp_pose(target_.p, position(*stand), stand->yaw, p_.stand_half_m, p_.wheel_clear_m,
          p_.grasp_y_min_m, reach, cp.grasp_depth_m, p_.grasp_x_m, &w);
        if (sg) {
          best = sg;
          best_heading_map = h;
          break;
        }
        why = w;
      }
      if (!best) {
        retries_.exclude(target_.cls, target_.p);
        pending_fail_ = why + " (모든 면)";
        return;
      }
      g = best->robot;
      final_cell_ = {p_.grasp_x_m, best->y};
      RCLCPP_INFO(get_logger(), "%s: 파지 면 %.0f°, 물체 y %.3f m", station_.c_str(), best_heading_map * 180 / M_PI,
        best->y);
      // 다른 면일 수 있으니 Nav2 로 그 면의 pre-pose 까지, 마지막은 odom 직선 (tick_final_move)
      final_goal_ = g;
      const Pose2d pre_odom = pre_pose(g, p_.final_pre_m);
      // odom → map (map_odom 의 역변환)
      const double c = std::cos(map_odom->yaw), s2 = std::sin(map_odom->yaw);
      const double dx = pre_odom.x - map_odom->x, dy = pre_odom.y - map_odom->y;
      send_nav(map_pose(Pose2d{c * dx + s2 * dy, -s2 * dx + c * dy, wrap_angle(pre_odom.yaw - map_odom->yaw)}));
      sub_ = 30;
      return;
    }
    // 물체 옆을 지나가므로 마지막 구간은 진행 방향으로 직진만 (전방 섹터 좁게)
    start_motion({
        Segment{pre_pose(g, p_.final_pre_m), false, p_.front_half_angle_deg * kDeg},
        Segment{g, false, p_.final_front_half_angle_deg * kDeg}});
  }

  void tick_final_move()
  {
    if (stations() && sub_ == 30) {  // Nav2 로 pre-pose 이동 중
      if (nav_result_) {
        const auto [ok, msg] = *nav_result_;
        nav_result_.reset();
        nav_active_ = false;
        if (!ok) {
          finish(false, "파지 면 앞 Nav2 실패: " + msg);
          return;
        }
        start_motion({
            Segment{pre_pose(final_goal_, p_.final_pre_m), false, p_.front_half_angle_deg * kDeg},
            Segment{final_goal_, false, p_.final_front_half_angle_deg * kDeg}});
        sub_ = 31;
      } else if (nav_elapsed() > p_.nav2_timeout_s) {
        cancel_nav();
        finish(false, "파지 면 앞 Nav2 시간 초과");
      }
      return;
    }
    std::string why;
    switch (tick_motion(why)) {
      case MoveResult::DONE: {
          const Vec2 local = to_local(*pose_, target_.p);
          const double err = distance(local, final_cell_);
          char buf[128];
          std::snprintf(buf, sizeof(buf), "물체 base (%.3f, %.3f), cell 오차 %.3f m", local.x, local.y, err);
          finish(err <= p_.final_tolerance_m, buf);
          break;
        }
      case MoveResult::FAILED: finish(false, why); break;
      default: break;
    }
  }

  // ---------------- 팔 ----------------
  void send_arm(const ArmTask::Goal & goal)
  {
    arm_result_.reset();
    const unsigned seq = ++arm_seq_;
    arm_sent_ = now();
    if (!arm_client_->action_server_is_ready()) {
      arm_result_ = std::make_pair(false, std::string("/arm_task 서버 없음"));
      return;
    }
    rclcpp_action::Client<ArmTask>::SendGoalOptions o;
    o.goal_response_callback = [this, seq](rclcpp_action::ClientGoalHandle<ArmTask>::SharedPtr gh) {
        if (seq != arm_seq_) {
          if (gh) {
            arm_client_->async_cancel_goal(gh);  // 이미 취소된 요청이 늦게 수락됨
          }
          return;
        }
        if (!gh) {
          arm_result_ = std::make_pair(false, std::string("arm_task goal 거부"));
        }
        arm_gh_ = gh;
      };
    o.feedback_callback = [this, seq](rclcpp_action::ClientGoalHandle<ArmTask>::SharedPtr,
        const std::shared_ptr<const ArmTask::Feedback> fb) {
        if (seq == arm_seq_) {
          message_ = "팔: " + fb->stage;
        }
      };
    o.result_callback = [this, seq](const rclcpp_action::ClientGoalHandle<ArmTask>::WrappedResult & r) {
        if (seq != arm_seq_) {
          return;
        }
        arm_gh_.reset();
        if (r.code != rclcpp_action::ResultCode::SUCCEEDED || !r.result) {
          // arm_task_server 는 실패 사유를 abort 결과 message 에 담는다 (예: 빈손, IK 해 없음, Gate 거부)
          std::string why = r.result && !r.result->message.empty() ? r.result->message :
            std::string("결과 없음");
          arm_result_ = std::make_pair(false, std::string("arm_task ") +
            (r.code == rclcpp_action::ResultCode::CANCELED ? "취소" : "실패") + ": " + why);
          return;
        }
        char buf[64];
        std::snprintf(buf, sizeof(buf), " (gripper %.4f)", r.result->gripper_position);
        arm_result_ = std::make_pair(static_cast<bool>(r.result->success), r.result->message + buf);
      };
    arm_client_->async_send_goal(goal, o);
  }

  void cancel_arm()
  {
    ++arm_seq_;
    arm_result_.reset();
    if (arm_gh_) {
      arm_client_->async_cancel_goal(arm_gh_);
      arm_gh_.reset();
    }
  }

  void tick_arm(const char * what)
  {
    if (arm_result_) {
      const auto [ok, msg] = *arm_result_;
      arm_result_.reset();
      finish(ok, msg);
      return;
    }
    if ((now() - arm_sent_).seconds() > p_.arm_task_timeout_s) {
      cancel_arm();
      finish(false, std::string(what) + " 시간 초과");
    }
  }

  void enter_pick()
  {
    const ClassParams & cp = *p_.find(target_.cls);
    ArmTask::Goal g;
    g.task = ArmTask::Goal::PICK;
    g.target.header.frame_id = p_.odom_frame;
    // stamp 0 = arm_task_server 가 최신 TF 로 변환 (물체는 odom 에 고정이라 시각 무관)
    // 파지점: 물체 중심에서 팔 방향 안쪽으로 grasp_inward_m (joint1 축 위치는 현재 odom 자세로 계산)
    const Vec2 j1{pose_->x + std::cos(pose_->yaw) * j1x_, pose_->y + std::sin(pose_->yaw) * j1x_};
    const Vec2 gp = stations() ? target_.p : grasp_point(cp, j1, target_.p);
    g.target.point.x = gp.x;
    g.target.point.y = gp.y;
    g.target.point.z = cp.grasp_height_m;  // odom z = 바닥 가정
    g.approach_pitch_rad = cp.approach_pitch_deg * kDeg;
    if (stations()) {  // 빈손 판정·손가락 깊이 (arm_task_server)
      g.object_width_m = cp.grasp_width_m;
      g.grasp_depth_m = cp.grasp_depth_m;
    }
    send_arm(g);
  }

  void enter_place()
  {
    ArmTask::Goal g;
    g.task = ArmTask::Goal::PLACE;
    const ClassParams & cp = *p_.find(target_.cls);
    g.place_pose = cp.place_pose;
    if (stations()) {  // 놓기 전에 아직 쥐고 있는지 (운반 중 떨어뜨림)
      g.object_width_m = cp.grasp_width_m;
      g.grasp_depth_m = cp.grasp_depth_m;
    }
    send_arm(g);
  }

  void enter_recover()
  {
    motion_.clear();
    request_stop();
    cancel_nav();
    cancel_arm();
    // 팔 서버가 빈손을 확인한 실패(놓기 전 빈손·들어 올린 뒤 빈손 등)면 더는 들고 있지 않다
    if (picked_ && (fail_reason_.find("빈손") != std::string::npos ||
      fail_reason_.find("떨어뜨림") != std::string::npos))
    {
      set_picked(false);
    }
    ArmTask::Goal g;
    // 물체를 든 채로 HOME(정면)으로 접으면 매달린 물체가 LiDAR 앞을 가린다 → 옆 운반 자세 유지
    g.task = picked_ ? ArmTask::Goal::CARRY : ArmTask::Goal::HOME;
    send_arm(g);
    sub_ = 0;  // 0 = 팔 HOME, 1 = 물러나기
  }

  // 팔 HOME 이 끝난 뒤에만 바퀴를 움직인다. 목표가 카메라 시야 밖(standoff 보다 가까움)이면
  // 물체를 바라보며 standoff 거리로 물러나 다음 SEARCH 에서 다시 보이게 한다 (항상 전진 주행).
  void tick_recover()
  {
    if (sub_ == 0) {
      if (!arm_result_) {
        tick_arm("팔 HOME");
        return;
      }
      const auto [ok, msg] = *arm_result_;
      arm_result_.reset();
      if (!ok) {
        finish(false, msg);
        return;
      }
      // 수거함 옆에서 실패하면(놓기 전 빈손 등) 왼쪽 footprint 가 수거함과 겹쳐 Nav2 가 출발하지 못했다
      // (code 6) → 정상 흐름의 VERIFY 처럼 수거함 앞 확인 자세까지 odom 으로 떨어진 뒤 SEARCH
      if (stations() && at_bin_ && target_valid_ && odom_fresh()) {
        at_bin_ = false;
        const ClassParams & cp = *p_.find(target_.cls);
        const auto g = cp.bin_verify_pose.size() == 3 ?
          to_odom(Pose2d{cp.bin_verify_pose[0], cp.bin_verify_pose[1], cp.bin_verify_pose[2]}) : std::nullopt;
        if (g) {
          start_motion({Segment{*g, false, p_.front_half_angle_deg * kDeg}});
          sub_ = 1;
          return;
        }
      }
      // 물품을 든 채 다음 받침대로 가서 또 집으려 하면 안 된다 (수거함 이동 실패 등) → 멈추고 사람에게 알림
      if (picked_ && stations()) {
        finish(false, "물품을 든 채 복구됨 (" + fail_reason_ + ") — 다음 받침대로 가지 않고 정지");
        return;
      }
      // stations 모드는 받침대·벽이 가까워 뒤로 물러나지 않는다 (다음 SEARCH 가 Nav2 로 관측 자세에 간다)
      if (!target_valid_ || stations() || !odom_fresh() ||
        distance(position(*pose_), target_.p) >= p_.standoff_m - p_.go.position_tolerance)
      {
        finish(true, msg);
        return;
      }
      const Pose2d g = verify_pose(*pose_, target_.p, p_.standoff_m, 1e9);
      start_motion({Segment{g, false, p_.front_half_angle_deg * kDeg}});
      sub_ = 1;
      return;
    }
    std::string why;
    switch (tick_motion(why)) {
      case MoveResult::DONE: finish(true, stations() ? "수거함에서 물러남" : "HOME 후 목표에서 물러남"); break;
      case MoveResult::FAILED: finish(false, "물러나기 실패: " + why); break;
      default: break;
    }
  }

  // ---------------- TO_BIN ----------------
  void enter_to_bin()
  {
    nav_active_ = false;
    nav_result_.reset();
    set_picked(true);
    at_bin_ = false;
    sub_ = 0;
    const ClassParams & cp = *p_.find(target_.cls);
    if (cp.bin_pose.size() != 3) {
      nav_result_ = std::make_pair(false, cp.name + ".bin_pose 가 비어 있음 — 수거함 위치를 측정해 넣을 것");
      return;
    }
    if (stations()) {
      // 먼저 들어온 길(pre-pose)로 똑바로 후진: 받침대 옆에서 Nav2 가 제자리 회전하면 왼쪽에 든 물품이
      // 받침대를 쳐서 빠졌다 (Isaac). 그 뒤 Nav2 로 수거함 앞 (final_pre_m 뒤) 까지, 마지막은 odom 직선.
      if (p_.pick_backout_m > 0.0 && odom_fresh()) {
        const Pose2d back{pose_->x - p_.pick_backout_m * std::cos(pose_->yaw),
          pose_->y - p_.pick_backout_m * std::sin(pose_->yaw), pose_->yaw};
        start_motion({Segment{back, false, p_.final_front_half_angle_deg * kDeg, true}});
        sub_ = 19;
        return;
      }
      send_bin_nav(cp);
      return;
    }
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = p_.bin_frame;
    goal.header.stamp = now();
    goal.pose.position.x = cp.bin_pose[0];
    goal.pose.position.y = cp.bin_pose[1];
    tf2::Quaternion q;
    q.setRPY(0, 0, cp.bin_pose[2]);
    goal.pose.orientation = tf2::toMsg(q);

    if (p_.use_nav2 && nav_client_->action_server_is_ready()) {
      send_nav(goal);
      return;
    }
    if (p_.use_nav2) {
      RCLCPP_WARN(get_logger(), "use_nav2=true 이지만 %s 서버 없음 — odom 직선 이동", p_.nav2_action.c_str());
    }
    if (p_.bin_frame != p_.odom_frame) {
      try {
        const auto tf = tf_buffer_->lookupTransform(p_.odom_frame, p_.bin_frame, tf2::TimePointZero);
        geometry_msgs::msg::PoseStamped out;
        tf2::doTransform(goal, out, tf);
        goal = out;
      } catch (const tf2::TransformException & e) {
        nav_result_ = std::make_pair(false, std::string("bin_frame 변환 실패: ") + e.what());
        return;
      }
    }
    start_motion({Segment{
        Pose2d{goal.pose.position.x, goal.pose.position.y, tf2::getYaw(goal.pose.orientation)}, false,
        p_.front_half_angle_deg * kDeg}});
  }

  void send_nav(const geometry_msgs::msg::PoseStamped & pose)
  {
    const unsigned seq = ++nav_seq_;
    nav_active_ = true;
    nav_sent_ = now();
    NavigateToPose::Goal g;
    g.pose = pose;
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions o;
    o.goal_response_callback = [this, seq](rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr gh) {
        if (seq != nav_seq_) {
          if (gh) {
            nav_client_->async_cancel_goal(gh);
          }
          return;
        }
        if (!gh) {
          nav_result_ = std::make_pair(false, std::string("Nav2 goal 거부"));
        }
        nav_gh_ = gh;
      };
    o.result_callback = [this, seq](const rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult & r) {
        if (seq != nav_seq_) {
          return;
        }
        nav_gh_.reset();
        nav_result_ = std::make_pair(r.code == rclcpp_action::ResultCode::SUCCEEDED,
          "Nav2 code " + std::to_string(static_cast<int>(r.code)));
      };
    nav_client_->async_send_goal(g, o);
  }

  void cancel_nav()
  {
    ++nav_seq_;
    nav_active_ = false;
    if (nav_gh_) {
      nav_client_->async_cancel_goal(nav_gh_);
      nav_gh_.reset();
    }
  }

  void send_bin_nav(const ClassParams & cp)
  {
    const Pose2d b{cp.bin_pose[0], cp.bin_pose[1], cp.bin_pose[2]};
    const auto & a = cp.bin_approach_pose;
    send_nav(map_pose(a.size() == 3 ? Pose2d{a[0], a[1], a[2]} : pre_pose(b, p_.final_pre_m)));
    sub_ = 20;
  }

  void tick_to_bin()
  {
    if (stations() && sub_ == 19) {  // 받침대에서 후진
      std::string why;
      switch (tick_motion(why)) {
        case MoveResult::DONE: send_bin_nav(*p_.find(target_.cls)); break;
        case MoveResult::FAILED: finish(false, "받침대에서 후진 실패: " + why); break;
        default: break;
      }
      return;
    }
    if (stations() && sub_ == 20 && nav_result_) {
      const auto [ok, msg] = *nav_result_;
      nav_result_.reset();
      nav_active_ = false;
      if (!ok) {
        finish(false, "수거함 앞 Nav2 실패: " + msg);
        return;
      }
      sub_ = 22;
      start_relocalize();
      return;
    }
    if (stations() && sub_ == 22) {  // 수거함 위치(map)로 odom 직선 목표를 만들기 전에 위치를 다시 맞춘다
      if (!tick_relocalize()) {
        return;
      }
      const ClassParams & cp = *p_.find(target_.cls);
      const auto g = to_odom(Pose2d{cp.bin_pose[0], cp.bin_pose[1], cp.bin_pose[2]});
      if (!g) {
        finish(false, "map→odom TF 없음");
        return;
      }
      start_motion({Segment{*g, false, p_.final_front_half_angle_deg * kDeg}});
      at_bin_ = true;
      sub_ = 21;
      return;
    }
    if (nav_result_) {
      const auto [ok, msg] = *nav_result_;
      nav_result_.reset();
      nav_active_ = false;
      finish(ok, msg);
      return;
    }
    if (nav_active_) {
      if (nav_elapsed() > p_.nav2_timeout_s) {
        cancel_nav();
        finish(false, "Nav2 시간 초과");
      }
      return;
    }
    tick_move_state();
  }

  // ---------------- Nav2 footprint ----------------
  void publish_footprint()
  {
    if (footprint_pubs_.empty() || state_ == State::IDLE || state_ == State::CONFIG_ERROR) {
      return;  // 미션 밖에서는 launch 기본값 (넓은 쪽) 을 건드리지 않음
    }
    const auto & f = picked_ ? p_.footprint_carry : p_.footprint_empty;
    geometry_msgs::msg::Polygon poly;
    for (size_t i = 0; i + 1 < f.size(); i += 2) {
      geometry_msgs::msg::Point32 pt;
      pt.x = static_cast<float>(f[i]);
      pt.y = static_cast<float>(f[i + 1]);
      poly.points.push_back(pt);
    }
    for (const auto & pub : footprint_pubs_) {
      pub->publish(poly);
    }
    if (speed_limit_pub_) {  // 든 동안 Nav2(MPPI) 속도도 같은 비율로. 0 = 제한 없음
      nav2_msgs::msg::SpeedLimit lim;
      lim.percentage = true;
      lim.speed_limit = picked_ && p_.carry_speed_scale < 1.0 ? 100.0 * p_.carry_speed_scale : 0.0;
      speed_limit_pub_->publish(lim);
    }
  }

  // odom 직선·회전 이동 한계. 물품을 든 동안은 carry_speed_scale 만큼 느리게
  GoToParams motion_params() const
  {
    GoToParams g = p_.go;
    if (picked_) {
      g.max_linear *= p_.carry_speed_scale;
      g.max_angular *= p_.carry_speed_scale;
      g.min_linear = std::min(g.min_linear, g.max_linear);
      g.min_angular = std::min(g.min_angular, g.max_angular);
    }
    return g;
  }

  void set_picked(bool picked)
  {
    const bool changed = picked != picked_;
    picked_ = picked;
    if (changed) {
      publish_footprint();
    }
  }

  // ---------------- AMCL 재보정 ----------------
  // 멈춘 채 /request_nomotion_update 를 0.3 s 마다 불러 AMCL 이 지금 스캔으로 다시 맞추게 한다.
  void start_relocalize()
  {
    request_stop();
    reloc_since_ = now();
    reloc_last_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  }

  // true = 끝남 (끔·서비스 없음 포함)
  bool tick_relocalize()
  {
    if (p_.relocalize_s <= 0.0 || !reloc_client_->service_is_ready()) {
      return true;
    }
    if ((now() - reloc_since_).seconds() >= p_.relocalize_s) {
      return true;
    }
    send_cmd(0.0, 0.0);
    if ((now() - reloc_last_).seconds() >= 0.3) {
      reloc_last_ = now();
      reloc_client_->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
    }
    return false;
  }

  // ---------------- stations 모드 ----------------
  bool stations() const { return p_.mode == "stations"; }

  const StationParams * current_station() const
  {
    for (const auto & st : p_.stations) {
      if (st.name == station_) {
        return &st;
      }
    }
    return nullptr;
  }

  geometry_msgs::msg::PoseStamped map_pose(const Pose2d & p) const
  {
    geometry_msgs::msg::PoseStamped g;
    g.header.frame_id = p_.map_frame;
    g.header.stamp = now();
    g.pose.position.x = p.x;
    g.pose.position.y = p.y;
    tf2::Quaternion q;
    q.setRPY(0, 0, p.yaw);
    g.pose.orientation = tf2::toMsg(q);
    return g;
  }

  // map 자세 → odom 자세 (최신 TF). AMCL 이 map→odom 을 낸다.
  std::optional<Pose2d> to_odom(const Pose2d & p) const
  {
    try {
      const auto tf = tf_buffer_->lookupTransform(p_.odom_frame, p_.map_frame, tf2::TimePointZero);
      geometry_msgs::msg::PoseStamped out;
      tf2::doTransform(map_pose(p), out, tf);
      return Pose2d{out.pose.position.x, out.pose.position.y, tf2::getYaw(out.pose.orientation)};
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  // 남은 받침대 중 현재 위치에서 가장 가까운 곳(Nav2 경로 길이, 없으면 직선)으로. 없으면 SEARCH 를 "목표 없음" 으로 끝낸다.
  void start_station()
  {
    merger_.clear();
    rank_idx_.clear();
    for (size_t i = 0; i < p_.stations.size(); ++i) {
      if (station_state_[i] == 0) {
        rank_idx_.push_back(i);
      }
    }
    if (rank_idx_.empty()) {
      station_.clear();
      pending_search_done_ = true;
      return;
    }
    if (!only_.empty()) {  // 앞서 요청 종류를 본 받침대가 있으면 거기부터 (나머지는 그다음에)
      std::vector<size_t> known;
      for (const size_t i : rank_idx_) {
        if (seen_has(i, only_)) {
          known.push_back(i);
        }
      }
      if (!known.empty() && known.size() < rank_idx_.size()) {
        RCLCPP_INFO(get_logger(), "앞서 %s 를 본 받침대 %zu 곳부터", join(only_).c_str(), known.size());
        rank_idx_ = known;
      }
    }
    rank_len_.assign(rank_idx_.size(), std::nullopt);
    rank_line_.assign(rank_idx_.size(), 0.0);
    for (size_t k = 0; k < rank_idx_.size(); ++k) {
      const auto & o = p_.stations[rank_idx_[k]].observe_pose;
      const auto g = to_odom(Pose2d{o[0], o[1], o[2]});
      rank_line_[k] = g && pose_ ? distance(position(*pose_), position(*g)) : static_cast<double>(k);
    }
    rank_done_ = 0;
    rank_since_ = steady_.now();
    const unsigned seq = ++rank_seq_;
    sub_ = 9;
    if (rank_idx_.size() == 1 || !path_client_->action_server_is_ready()) {
      rank_done_ = rank_idx_.size();  // 경로 계획 없이 직선거리로
      return;
    }
    send_rank_request(0, seq);
  }

  // 받침대 k 까지 경로 계획. planner_server 는 새 요청이 오면 앞 요청을 취소하므로 하나씩 차례로 보낸다
  void send_rank_request(size_t k, unsigned seq)
  {
    if (seq != rank_seq_ || k >= rank_idx_.size()) {
      return;
    }
    const auto & o = p_.stations[rank_idx_[k]].observe_pose;
    ComputePathToPose::Goal g;
    g.goal = map_pose(Pose2d{o[0], o[1], o[2]});
    g.use_start = false;  // 현재 위치에서
    rclcpp_action::Client<ComputePathToPose>::SendGoalOptions opt;
    opt.goal_response_callback = [this, seq, k](rclcpp_action::ClientGoalHandle<ComputePathToPose>::SharedPtr gh) {
        if (!gh && seq == rank_seq_) {
          ++rank_done_;
          send_rank_request(k + 1, seq);
        }
      };
    opt.result_callback = [this, seq, k](const rclcpp_action::ClientGoalHandle<ComputePathToPose>::WrappedResult & r) {
        if (seq != rank_seq_) {return;}
        if (r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result && !r.result->path.poses.empty()) {
          std::vector<Vec2> pts;
          for (const auto & ps : r.result->path.poses) {
            pts.push_back({ps.pose.position.x, ps.pose.position.y});
          }
          rank_len_[k] = path_length(pts);
        }
        ++rank_done_;
        send_rank_request(k + 1, seq);
      };
    path_client_->async_send_goal(g, opt);
  }

  // 경로 길이가 다 오면(또는 시간 초과) 가장 가까운 받침대로 Nav2
  void tick_station_rank()
  {
    if (rank_done_ < rank_idx_.size() && (steady_.now() - rank_since_).seconds() < p_.rank_timeout_s) {
      return;
    }
    ++rank_seq_;  // 늦게 오는 결과 무시
    const auto k = nearest_station(rank_len_, rank_line_);
    std::ostringstream order;
    order.precision(2);
    order << std::fixed;
    for (size_t j = 0; j < rank_idx_.size(); ++j) {
      order << (j ? ", " : "") << p_.stations[rank_idx_[j]].name << " ";
      if (rank_len_[j]) {
        order << *rank_len_[j] << " m";
      } else {
        order << "직선 " << rank_line_[j] << " m";
      }
    }
    RCLCPP_INFO(get_logger(), "다음 받침대: %s (경로 길이: %s)", p_.stations[rank_idx_[*k]].name.c_str(),
      order.str().c_str());
    go_station(rank_idx_[*k]);
  }

  void go_station(size_t i)
  {
    station_i_ = i;
    const StationParams & st = p_.stations[i];
    station_ = st.name;
    nav_result_.reset();
    send_nav(map_pose(Pose2d{st.observe_pose[0], st.observe_pose[1], st.observe_pose[2]}));
    message_ = st.name + " 로 이동";
    RCLCPP_INFO(get_logger(), "%s 관측 자세로 Nav2", st.name.c_str());
    sub_ = 10;
  }

  void tick_station_search()
  {
    if (pending_search_done_) {
      pending_search_done_ = false;
      finish(true, "모든 받침대 확인", false);
      return;
    }
    if (sub_ == 9) {  // 받침대 순서 정하는 중
      tick_station_rank();
      return;
    }
    if (sub_ == 10) {  // Nav2 이동 중
      if (nav_result_) {
        const auto [ok, msg] = *nav_result_;
        nav_result_.reset();
        nav_active_ = false;
        if (!ok) {
          // 길이 막혔다 (장애물 등). 충돌하지 않도록 멈춘 채 이 받침대를 건너뛴다
          request_stop();
          station_state_[station_i_] = 2;
          RCLCPP_WARN(get_logger(), "%s 로 갈 수 없음 (%s) — 정지 후 건너뜀", station_.c_str(), msg.c_str());
          record_.stages.push_back(StageRecord{"NAV_" + station_, now().seconds(), now().seconds(), "fail", msg});
          start_station();
          return;
        }
        sub_ = 12;
        start_relocalize();
      } else if (nav_elapsed() > p_.nav2_timeout_s) {
        cancel_nav();
        request_stop();
        station_state_[station_i_] = 2;
        RCLCPP_WARN(get_logger(), "%s Nav2 시간 초과 — 정지 후 건너뜀", station_.c_str());
        start_station();
      }
      return;
    }
    if (sub_ == 12) {  // 받침대 영역이 map 기준이라 관측 전에 위치를 다시 맞춘다
      if (tick_relocalize()) {
        sub_ = 11;
        start_observing();
      }
      return;
    }
    if ((now() - observe_since_).seconds() < p_.search_dwell_s) {
      return;
    }
    observing_ = false;
    const auto & cs = merger_.clusters();
    remember_station(station_i_, cs);
    const auto idx = select_target(cs, *pose_, select_params(), retries_);
    if (!idx) {
      std::string seen;
      for (const auto & c : cs) {
        seen += (seen.empty() ? "" : ",") + c.cls;
      }
      RCLCPP_INFO(get_logger(), "%s: 집을 물품 없음 (보인 것 %zu 묶음%s%s)", station_.c_str(), cs.size(),
        seen.empty() ? "" : ": ", seen.c_str());
      station_state_[station_i_] = 1;
      start_station();
      return;
    }
    select_and_finish();
  }

  void on_bin_objects(const recycle_interfaces::msg::DetectedObjectArray & m)
  {
    if (!stations() || state_ != State::VERIFY || sub_ != 1 || !target_valid_) {
      return;
    }
    if ((now() - observe_since_).seconds() < p_.observe_settle_s) {
      return;
    }
    const ClassParams & cp = *p_.find(target_.cls);
    ++bin_frames_;
    for (const auto & o : m.objects) {
      if (o.source_label == cp.bin_region) {
        ++bin_hits_;
        break;
      }
    }
  }

  // ---------------- VERIFY ----------------
  void enter_verify()
  {
    verify_hits_ = 0;
    set_picked(false);
    if (!odom_fresh()) {
      pending_fail_ = odom_lost();
      return;
    }
    if (stations()) {  // 수거함 안을 볼 수 있는 자세로 가서 수거함 영역 탐지로 확인
      const ClassParams & cp = *p_.find(target_.cls);
      const auto g = cp.bin_verify_pose.size() == 3 ?
        to_odom(Pose2d{cp.bin_verify_pose[0], cp.bin_verify_pose[1], cp.bin_verify_pose[2]}) : std::nullopt;
      if (!g) {
        pending_fail_ = cp.name + ".bin_verify_pose 없음 또는 map→odom TF 없음";
        return;
      }
      bin_hits_ = bin_frames_ = 0;
      start_motion({Segment{*g, false, p_.front_half_angle_deg * kDeg}});
      sub_ = 0;
      return;
    }
    const Pose2d g = verify_pose(*pose_, target_.p, p_.verify_min_distance_m, p_.verify_max_distance_m);
    const bool rotate_only = distance(position(*pose_), position(g)) < p_.go.position_tolerance;
    start_motion({Segment{g, rotate_only, p_.front_half_angle_deg * kDeg}});
    sub_ = 0;  // 0 = 이동, 1 = 관측
  }

  void tick_verify()
  {
    if (sub_ == 0) {
      std::string why;
      switch (tick_motion(why)) {
        case MoveResult::DONE:
          at_bin_ = false;
          sub_ = stations() ? 2 : 1;  // stations: 수거함 영역(map) 을 보기 전에 위치를 다시 맞춘다
          if (sub_ == 2) {
            start_relocalize();
            break;
          }
          verify_hits_ = 0;
          start_observing();
          verify_since_ = now();
          break;
        case MoveResult::FAILED: finish(false, why); break;
        default: break;
      }
      return;
    }
    if (sub_ == 2) {
      if (tick_relocalize()) {
        sub_ = 1;
        bin_hits_ = bin_frames_ = 0;
        start_observing();
        verify_since_ = now();
      }
      return;
    }
    if (stations()) {
      if (bin_frames_ >= p_.verify_frames) {
        const std::string r = std::to_string(bin_hits_) + "/" + std::to_string(bin_frames_) + " 프레임에서 수거함 안에 보임";
        // 잡음으로 통과하지 않게 과반 프레임에서 보여야 성공
        if (bin_hits_ >= p_.verify_min_hits && 2 * bin_hits_ > bin_frames_) {
          if (const StationParams * st = current_station()) {
            const size_t i = st - p_.stations.data();
            station_state_[i] = 1;  // 이 받침대 완료
            if (seen_[i]) {  // 기억에서 수거한 것 하나 빼기
              auto & v = *seen_[i];
              const auto it = std::find(v.begin(), v.end(), target_.cls);
              if (it != v.end()) {
                v.erase(it);
              }
            }
          }
          finish(true, r);
        } else {
          finish(false, "수거함 안에 물체가 안 보임 (" + r + ")");
        }
      } else if ((now() - verify_since_).seconds() > p_.verify_timeout_s) {
        finish(false, "수거함 확인 프레임 부족 " + std::to_string(bin_frames_) + "/" + std::to_string(p_.verify_frames));
      }
      return;
    }
    if (frames_seen_ >= p_.verify_frames) {
      const std::string r = std::to_string(verify_hits_) + "/" + std::to_string(frames_seen_) + " 프레임에서 원위치에 보임";
      if (verify_hits_ >= p_.verify_min_hits) {
        finish(false, "물체가 아직 원위치에 있음 (" + r + ")");
      } else {
        finish(true, r);
      }
      return;
    }
    if ((now() - verify_since_).seconds() > p_.verify_timeout_s) {
      finish(false, "확인 프레임 부족 " + std::to_string(frames_seen_) + "/" + std::to_string(p_.verify_frames));
    }
  }

  // ---------------- 멤버 ----------------
  struct Target
  {
    std::string cls;
    Vec2 p;
    double z = 0.0;
  };

  MissionParams p_;
  rclcpp::Clock steady_;
  State state_ = State::IDLE;
  rclcpp::Time state_since_{0, 0, RCL_ROS_TIME};  // 동작 시간은 ROS 시계 (시뮬레이션 시간 기준)
  int sub_ = 0;
  std::string message_;
  std::string pending_fail_;  // enter_* 에서 바로 실패할 때, 다음 tick 에서 finish(false)
  bool grasp_checked_ = false;

  std::optional<Pose2d> pose_;
  rclcpp::Time odom_rx_{0, 0, RCL_STEADY_TIME};
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  rclcpp::Time scan_rx_{0, 0, RCL_STEADY_TIME};

  bool observing_ = false;
  rclcpp::Time observe_since_{0, 0, RCL_ROS_TIME};  // 동작 시간은 ROS 시계 (시뮬레이션 시간 기준)
  int frames_seen_ = 0;
  std::vector<Observation> reobs_;
  int verify_hits_ = 0;
  rclcpp::Time verify_since_{0, 0, RCL_ROS_TIME};  // 동작 시간은 ROS 시계 (시뮬레이션 시간 기준)
  int search_index_ = 0;
  int search_positions_ = 1;

  Target target_;
  bool target_valid_ = false;
  RetryBook retries_;
  ObservationMerger merger_;

  unsigned cycle_ = 0, succeeded_ = 0, failed_ = 0;
  bool cycle_open_ = false;
  CycleRecord record_;
  StageRecord stage_;
  bool stage_open_ = false;
  std::string fail_reason_;
  JsonlWriter log_;

  int stop_left_ = 0;

  unsigned arm_seq_ = 0;
  rclcpp::Time arm_sent_{0, 0, RCL_ROS_TIME};  // 동작 시간은 ROS 시계 (시뮬레이션 시간 기준)
  std::optional<std::pair<bool, std::string>> arm_result_;
  rclcpp_action::ClientGoalHandle<ArmTask>::SharedPtr arm_gh_;
  unsigned nav_seq_ = 0;
  bool nav_active_ = false;
  std::optional<std::pair<bool, std::string>> nav_result_;
  rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr nav_gh_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr hb_pub_;
  rclcpp::Publisher<recycle_interfaces::msg::MissionStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<recycle_interfaces::msg::DetectedObjectArray>::SharedPtr objects_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr desc_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Service<Trigger>::SharedPtr start_srv_, stop_srv_;
  rclcpp::Service<recycle_interfaces::srv::Collect>::SharedPtr collect_srv_;
  std::vector<std::string> only_;  // 대상 지정 수거 종류 (비면 전부)
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr reloc_client_;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr> footprint_pubs_;
  rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr speed_limit_pub_;
  rclcpp::TimerBase::SharedPtr footprint_timer_;
  rclcpp::Time nav_sent_{0, 0, RCL_ROS_TIME};
  bool at_bin_ = false;  // 수거함 옆 (stations: odom 직선으로 붙은 뒤 ~ VERIFY 로 떠날 때까지)
  rclcpp::Time reloc_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time reloc_last_{0, 0, RCL_ROS_TIME};
  rclcpp_action::Client<ArmTask>::SharedPtr arm_client_;
  rclcpp::Client<recycle_interfaces::srv::CheckObject>::SharedPtr vlm_client_;
  std::optional<rclcpp::Client<recycle_interfaces::srv::CheckObject>::SharedFuture> vlm_pending_;
  rclcpp::Time vlm_since_{0, 0, RCL_STEADY_TIME};
  int64_t vlm_request_id_ = 0;
  double j1x_ = -0.08;  // base_footprint 기준 joint1 축 x (robot_description 에서 갱신)
  // stations 모드
  std::vector<std::optional<std::vector<std::string>>> seen_;  // 받침대별 마지막 관측 종류 (모르면 nullopt)
  std::vector<int> station_state_;  // 0 대기, 1 완료(비었거나 처리함), 2 갈 수 없음, 3 이번 작업 구역 아님
  // 받침대 순서 (start_station → tick_station_rank)
  rclcpp_action::Client<ComputePathToPose>::SharedPtr path_client_;
  std::vector<size_t> rank_idx_;
  std::vector<std::optional<double>> rank_len_;
  std::vector<double> rank_line_;
  size_t rank_done_ = 0;
  unsigned rank_seq_ = 0;
  rclcpp::Time rank_since_{0, 0, RCL_STEADY_TIME};
  // 작업 대기열 (/mission/collect, /mission/start)
  Task task_;
  std::deque<Task> queue_;
  bool pending_next_ = false;
  size_t station_i_ = 0;
  std::string station_;
  bool pending_search_done_ = false;
  bool picked_ = false;             // 물체를 들고 있음 (RECOVER 때 HOME 대신 CARRY)
  Vec2 final_cell_;
  Pose2d final_goal_;
  int bin_hits_ = 0, bin_frames_ = 0;
  std::string pending_ok_;
  rclcpp::Subscription<recycle_interfaces::msg::DetectedObjectArray>::SharedPtr bin_sub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::TimerBase::SharedPtr control_timer_, status_timer_, hb_timer_;
};

}  // namespace recycle_mission

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    auto node = std::make_shared<recycle_mission::MissionManager>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "mission_manager 종료: %s\n", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
