// Safety Gate: 모든 바퀴·팔·그리퍼 명령이 지나가는 C++ 노드.
//
// 바퀴:  /cmd_vel (TwistStamped) → 속도·가속 제한, timeout, E-stop → /safety/cmd_vel_out
// 팔:    /safety/arm/follow_joint_trajectory (action) 또는 /arm_controller/joint_trajectory (topic)
//        → 관절 한계(URDF - margin), 구간 속도, 충돌 근사 → /arm_controller/follow_joint_trajectory
// 그리퍼: 같은 방식 (충돌 검사 없음)
// 연속 스트림 모드 (stream.enabled, 기본 꺼짐): VLA 처럼 토픽으로 점 하나짜리 작은 걸음을 계속 보내는 입력.
//        현재값 대비 이동량 ≤ <채널>.stream_max_step 이면 첫 점 시간 하한을 stream.min_first_point_time 으로 낮추고,
//        실행 중인 goal 도 스트림에서 온 것일 때만 새 걸음으로 교체한다 (액션 경로 goal 은 끊지 않음).
//        스트림이 stream.timeout 넘게 끊기면 실행 중인 걸음을 취소해 현재 위치에 멈춘다.
// 판단은 모두 /safety/events 로 남긴다.
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "recycle_interfaces/msg/safety_event.hpp"
#include "recycle_interfaces/msg/safety_status.hpp"
#include "recycle_safety_gate/checks.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace recycle_safety_gate
{

using FollowJT = control_msgs::action::FollowJointTrajectory;
using GoalHandleServer = rclcpp_action::ServerGoalHandle<FollowJT>;
using GoalHandleClient = rclcpp_action::ClientGoalHandle<FollowJT>;
using namespace std::chrono_literals;

namespace
{

Trajectory to_plain(const trajectory_msgs::msg::JointTrajectory & msg)
{
  Trajectory t;
  t.joint_names = msg.joint_names;
  for (const auto & p : msg.points) {
    TrajectoryPoint q;
    q.positions = p.positions;
    q.velocities = p.velocities;
    q.time_from_start = rclcpp::Duration(p.time_from_start).seconds();
    t.points.push_back(q);
  }
  return t;
}

std::string summarize(const trajectory_msgs::msg::JointTrajectory & msg)
{
  std::ostringstream ss;
  ss.precision(3);
  ss << std::fixed << msg.points.size() << " pts";
  if (!msg.points.empty()) {
    const auto & last = msg.points.back();
    ss << ", T=" << rclcpp::Duration(last.time_from_start).seconds() << "s, end=[";
    for (size_t i = 0; i < last.positions.size() && i < msg.joint_names.size(); ++i) {
      ss << (i ? " " : "") << msg.joint_names[i] << ":" << last.positions[i];
    }
    ss << "]";
  }
  return ss.str();
}

}  // namespace

// 팔 또는 그리퍼 한 채널: 검사 → 하위 컨트롤러 액션으로 전달
struct Channel
{
  std::string name;
  std::vector<std::string> joints;
  TrajectoryLimits limits;
  std::unique_ptr<TrajectoryChecker> checker;
  rclcpp_action::Client<FollowJT>::SharedPtr downstream;
  rclcpp_action::Server<FollowJT>::SharedPtr server;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr topic;
  std::shared_ptr<GoalHandleServer> upstream_goal;  // 액션 요청일 때
  std::shared_future<GoalHandleClient::SharedPtr> pending;
  GoalHandleClient::SharedPtr active;
  bool busy = false;
  // 연속 스트림 모드
  double stream_max_step = 0.0;     // rad (그리퍼는 m)
  bool streaming = false;           // 실행 중인 goal 이 스트림 걸음인가
  std::chrono::steady_clock::time_point stream_time{};  // 마지막 스트림 걸음을 받은 시각 (sim 시간이 멈춰도 잼)
  bool cancel_requested = false;    // 응답 전 goal 을 취소해야 함 (스트림 끊김)
  GoalHandleClient::SharedPtr superseded;        // 교체된 직전 걸음 (E-stop·끊김 때 같이 취소)
  uint64_t gen = 0;                 // forward 마다 증가. 교체된 goal 의 늦은 콜백은 무시
};

class SafetyGate : public rclcpp::Node
{
public:
  SafetyGate()
  : Node("safety_gate")
  {
    base_limits_.max_linear = declare_parameter("base.max_linear", 0.15);
    base_limits_.max_angular = declare_parameter("base.max_angular", 0.8);
    base_limits_.max_linear_accel = declare_parameter("base.max_linear_accel", 0.5);
    base_limits_.max_angular_accel = declare_parameter("base.max_angular_accel", 2.0);
    base_timeout_ = declare_parameter("base.input_timeout", 0.3);
    const double rate = declare_parameter("base.output_rate", 30.0);
    require_heartbeat_ = declare_parameter("require_heartbeat", false);
    heartbeat_timeout_ = declare_parameter("heartbeat_timeout", 0.5);
    joint_state_timeout_ = declare_parameter("joint_state_timeout", 0.5);
    keepout_links_ = declare_parameter("keepout.links", std::vector<std::string>{"base_link", "camera_link"});
    keepout_margin_ = declare_parameter("keepout.margin", 0.02);

    arm_.name = "arm";
    arm_.joints = declare_parameter("arm.joints", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"});
    arm_.limits.limit_margin = declare_parameter("arm.limit_margin", 0.05);
    arm_.limits.max_velocity = declare_parameter("arm.max_velocity", 0.6);
    arm_.limits.min_first_point_time = declare_parameter("arm.min_first_point_time", 0.5);
    arm_.limits.max_duration = declare_parameter("arm.max_duration", 60.0);
    arm_.limits.check_collision = declare_parameter("arm.check_collision", true);
    arm_.limits.floor_clearance = declare_parameter("arm.floor_clearance", 0.01);
    arm_.limits.tip_floor_clearance = declare_parameter("arm.tip_floor_clearance", 0.0);
    arm_.limits.sample_step = declare_parameter("arm.sample_step", 0.02);
    gripper_.name = "gripper";
    gripper_.joints = declare_parameter("gripper.joints", std::vector<std::string>{"gripper_left_joint"});
    gripper_.limits.limit_margin = declare_parameter("gripper.limit_margin", 0.0);
    gripper_.limits.max_velocity = declare_parameter("gripper.max_velocity", 0.03);
    gripper_.limits.min_first_point_time = declare_parameter("gripper.min_first_point_time", 0.3);
    gripper_.limits.max_duration = declare_parameter("gripper.max_duration", 10.0);
    gripper_.limits.check_collision = false;
    stream_enabled_ = declare_parameter("stream.enabled", false);
    stream_min_first_ = declare_parameter("stream.min_first_point_time", 0.2);
    stream_timeout_ = declare_parameter("stream.timeout", 0.5);
    stream_min_period_ = declare_parameter("stream.min_period", 0.1);
    arm_.stream_max_step = declare_parameter("arm.stream_max_step", 0.1);
    gripper_.stream_max_step = declare_parameter("gripper.stream_max_step", 0.006);

    events_ = create_publisher<recycle_interfaces::msg::SafetyEvent>("/safety/events", 50);
    status_ = create_publisher<recycle_interfaces::msg::SafetyStatus>("/safety/status", 10);
    base_out_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      declare_parameter("base.output_topic", std::string("/safety/cmd_vel_out")), 10);
    base_in_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      declare_parameter("base.input_topic", std::string("/cmd_vel")), 10,
      [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        base_request_ = Twist2D{msg->twist.linear.x, msg->twist.angular.z};
        base_request_time_ = now();
        if (msg->twist.linear.y != 0.0 || msg->twist.linear.z != 0.0 ||
        msg->twist.angular.x != 0.0 || msg->twist.angular.y != 0.0)
        {
          event("base", "clip", "차동구동이 쓰지 않는 성분 무시", "", "");
        }
      });
    joint_states_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
          joints_now_[msg->name[i]] = msg->position[i];
        }
        joint_state_time_ = now();
      });
    robot_description_ = create_subscription<std_msgs::msg::String>(
      "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {load_model(msg->data);});
    estop_ = create_subscription<std_msgs::msg::Bool>(
      "/safety/estop", 10, [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        if (msg->data) {
          trigger_estop("/safety/estop");
        }
      });
    heartbeat_ = create_subscription<std_msgs::msg::Empty>(
      "/safety/heartbeat", 10, [this](std_msgs::msg::Empty::ConstSharedPtr) {
        std::lock_guard<std::mutex> lock(mutex_);
        heartbeat_time_ = now();
      });
    reset_ = create_service<std_srvs::srv::Trigger>(
      "/safety/reset", [this](std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr res) {
        std::lock_guard<std::mutex> lock(mutex_);
        estop_latched_ = false;
        last_reason_ = "reset";
        event("estop", "accept", "사람이 /safety/reset 호출", "", "");
        res->success = true;
        res->message = "E-stop 해제";
      });

    setup_channel(arm_, declare_parameter("arm.downstream_action",
      std::string("/arm_controller/follow_joint_trajectory")), "/safety/arm/follow_joint_trajectory",
      declare_parameter("arm.input_topic", std::string("/arm_controller/joint_trajectory")));
    setup_channel(gripper_, declare_parameter("gripper.downstream_action",
      std::string("/gripper_controller/follow_joint_trajectory")), "/safety/gripper/follow_joint_trajectory",
      declare_parameter("gripper.input_topic", std::string("/gripper_controller/joint_trajectory")));

    base_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this]() {base_tick();});
    status_timer_ = create_wall_timer(500ms, [this]() {publish_status();});
    if (stream_enabled_) {
      stream_timer_ = create_wall_timer(50ms, [this]() {stream_tick();});
    }
    heartbeat_time_ = now();
    last_base_tick_ = now();
    RCLCPP_INFO(get_logger(), "Safety Gate 시작: 바퀴 ≤ %.2f m/s, %.2f rad/s / heartbeat %s",
      base_limits_.max_linear, base_limits_.max_angular, require_heartbeat_ ? "필수" : "선택");
    if (stream_enabled_) {
      RCLCPP_WARN(get_logger(), "연속 스트림 모드 켜짐: 점 1개 · 이동량 팔 ≤ %.3f rad, 그리퍼 ≤ %.3f m 이면 "
        "첫 점 ≥ %.2f s 허용, 걸음 간격 ≥ %.2f s, 끊김 %.2f s 면 정지", arm_.stream_max_step,
        gripper_.stream_max_step, stream_min_first_, stream_min_period_, stream_timeout_);
    }
  }

private:
  // ------------------------------------------------------------ 공통
  void event(const std::string & channel, const std::string & verdict, const std::string & reason,
    const std::string & request, const std::string & command)
  {
    recycle_interfaces::msg::SafetyEvent e;
    e.header.stamp = now();
    e.channel = channel;
    e.verdict = verdict;
    e.reason = reason;
    e.request = request;
    e.command = command;
    events_->publish(e);
    // 바퀴 idle/timeout 감속 정지는 정상 동작이라 경고로 띄우지 않는다
    if (verdict == "reject" || (verdict == "stop" && (channel != "base" || reason == "estop"))) {
      RCLCPP_WARN(get_logger(), "[%s] %s: %s", channel.c_str(), verdict.c_str(), reason.c_str());
    }
  }

  void load_model(const std::string & xml)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    try {
      model_ = std::make_unique<recycle_kinematics::RobotModel>(
        recycle_kinematics::RobotModel::from_urdf_string(xml));
      arm_kin_ = std::make_unique<recycle_kinematics::ArmKinematics>(*model_);
      keepout_ = std::make_unique<recycle_kinematics::KeepOut>(*model_, keepout_links_, keepout_margin_);
      arm_.checker = std::make_unique<TrajectoryChecker>(*model_, arm_.joints, arm_.limits,
          keepout_.get(), arm_kin_.get());
      gripper_.checker = std::make_unique<TrajectoryChecker>(*model_, gripper_.joints, gripper_.limits);
      for (const auto & name : arm_.joints) {
        auto [lo, hi] = arm_.checker->limits(name);
        RCLCPP_INFO(get_logger(), "%s 안전 한계 [%.3f, %.3f] rad, 속도 ≤ %.2f", name.c_str(), lo, hi,
          arm_.checker->velocity_limit(name));
      }
    } catch (const std::exception & e) {
      arm_.checker.reset();
      gripper_.checker.reset();
      RCLCPP_ERROR(get_logger(), "robot_description 처리 실패, 팔 명령을 모두 거부합니다: %s", e.what());
    }
  }

  bool heartbeat_ok() const { return !require_heartbeat_ || (now() - heartbeat_time_).seconds() < heartbeat_timeout_; }

  void trigger_estop(const std::string & source)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!estop_latched_) {
      event("estop", "stop", "E-stop latch (" + source + ")", "", "");
    }
    estop_latched_ = true;
    last_reason_ = "E-stop: " + source;
    for (Channel * ch : {&arm_, &gripper_}) {
      abort_channel(*ch, "E-stop");
    }
    publish_base({0.0, 0.0});
  }

  // ------------------------------------------------------------ 바퀴
  void publish_base(const Twist2D & cmd)
  {
    geometry_msgs::msg::TwistStamped out;
    out.header.stamp = now();
    out.header.frame_id = "base_footprint";
    out.twist.linear.x = cmd.linear;
    out.twist.angular.z = cmd.angular;
    base_out_->publish(out);
    base_last_ = cmd;
  }

  void base_tick()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const rclcpp::Time t = now();
    const double dt = std::min((t - last_base_tick_).seconds(), 0.2);
    last_base_tick_ = t;
    std::string state;
    if (estop_latched_) {
      publish_base({0.0, 0.0});
      state = "estop";
    } else if (!heartbeat_ok()) {
      publish_base(decay_to_zero(base_last_, dt, base_limits_));
      state = "heartbeat";
    } else if (!base_request_ || (t - base_request_time_).seconds() > base_timeout_) {
      publish_base(decay_to_zero(base_last_, dt, base_limits_));
      state = base_request_ ? "timeout" : "idle";
    } else {
      const auto d = limit_base(*base_request_, base_last_, dt, base_limits_);
      publish_base(d.command);
      state = d.rejected ? "reject:" + d.reason : d.clipped ? "clip:" + d.reason : "ok";
    }
    if (state != base_state_) {  // 상태가 바뀔 때만 기록 (토픽 폭주 방지)
      std::ostringstream req;
      if (base_request_) {
        req << "v=" << base_request_->linear << " w=" << base_request_->angular;
      }
      const std::string verdict = state == "ok" ? "accept" : state.rfind("clip", 0) == 0 ? "clip" :
        state.rfind("reject", 0) == 0 ? "reject" : "stop";
      std::ostringstream cmd;
      cmd << "v=" << base_last_.linear << " w=" << base_last_.angular;
      event("base", verdict, state, req.str(), cmd.str());
      base_state_ = state;
    }
  }

  // ------------------------------------------------------------ 팔 / 그리퍼
  void setup_channel(Channel & ch, const std::string & downstream, const std::string & server_name,
    const std::string & input_topic)
  {
    ch.downstream = rclcpp_action::create_client<FollowJT>(this, downstream);
    ch.server = rclcpp_action::create_server<FollowJT>(
      this, server_name,
      [this, &ch](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowJT::Goal> goal) {
        std::lock_guard<std::mutex> lock(mutex_);
        const std::string why = validate(ch, goal->trajectory);
        if (!why.empty()) {
          event(ch.name, "reject", why, summarize(goal->trajectory), "");
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this, &ch](std::shared_ptr<GoalHandleServer>) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (ch.active) {
          ch.downstream->async_cancel_goal(ch.active);
        } else {
          ch.cancel_requested = true;  // 하위 goal 응답 전이면 goal_response 에서 취소
        }
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this, &ch](std::shared_ptr<GoalHandleServer> handle) {
        std::lock_guard<std::mutex> lock(mutex_);
        forward(ch, *handle->get_goal(), handle);
      });
    ch.topic = create_subscription<trajectory_msgs::msg::JointTrajectory>(
      input_topic, 10, [this, &ch](trajectory_msgs::msg::JointTrajectory::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        const bool stream = stream_enabled_ && ch.checker &&
        ch.checker->is_small_step(to_plain(*msg), joints_now_, ch.stream_max_step);
        std::string why = validate(ch, *msg, stream);
        if (why.empty() && stream) {
          // 끝점 속도·가속도·effort 는 JTC 가 보간에 써서 목표를 넘을 수 있다 → 스트림에서는 위치만 받는다
          for (const auto & p : msg->points) {
            if (!p.velocities.empty() || !p.accelerations.empty() || !p.effort.empty()) {
              why = "스트림 걸음에 velocities/accelerations/effort 금지";
            }
          }
          // 너무 잦은 교체는 방향을 계속 뒤집어 가속도 제한이 없어진다
          const double since = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - ch.stream_time).count();
          if (why.empty() && ch.busy && since < stream_min_period_) {
            why = "스트림 걸음 간격 " + std::to_string(since).substr(0, 5) + " s < " +
              std::to_string(stream_min_period_).substr(0, 4) + " s";
          }
        }
        if (!why.empty()) {
          event(ch.name, "reject", why + (stream ? " (stream)" : " (topic)"), summarize(*msg), "");
          return;
        }
        FollowJT::Goal goal;
        goal.trajectory = *msg;
        forward(ch, goal, nullptr, stream);
      });
  }

  // 호출 전 mutex_ 잠금. 빈 문자열 = 통과. stream: 연속 스트림 걸음 (토픽, 점 1개, 작은 이동량)
  std::string validate(Channel & ch, const trajectory_msgs::msg::JointTrajectory & traj, bool stream = false)
  {
    if (estop_latched_) {
      return "E-stop latch 중 (/safety/reset 필요)";
    }
    if (!heartbeat_ok()) {
      return "heartbeat 끊김";
    }
    if (!ch.checker) {
      return "robot_description 미수신";
    }
    if ((now() - joint_state_time_).seconds() > joint_state_timeout_) {
      return "joint_states 가 오래됨";
    }
    if (ch.busy && !(stream && ch.streaming)) {
      // 스트림 걸음이 교체할 수 있는 것은 스트림 걸음뿐. 액션 경로(arm_task_server) 동작은 끊지 않는다
      return "이전 " + ch.name + " 궤적 실행 중 (먼저 취소)";
    }
    if (!ch.downstream->action_server_is_ready()) {
      return "컨트롤러 액션 서버 없음 (컨트롤러 비활성?)";
    }
    const auto d = ch.checker->check(to_plain(traj), joints_now_,
        stream ? std::optional<double>(std::min(stream_min_first_, ch.limits.min_first_point_time)) :
        std::nullopt);
    if (!d.ok) {
      return d.reason;
    }
    if (!d.reason.empty()) {
      event(ch.name, "accept", d.reason, summarize(traj), "");
    }
    return {};
  }

  // 호출 전 mutex_ 잠금
  void forward(Channel & ch, const FollowJT::Goal & goal_in, std::shared_ptr<GoalHandleServer> upstream,
    bool stream = false)
  {
    FollowJT::Goal goal = goal_in;
    goal.trajectory.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);  // 지금 시작
    const bool replace = ch.busy;  // validate 를 통과했으니 스트림 걸음이 스트림 걸음을 교체하는 경우뿐
    if (replace && ch.active) {
      ch.superseded = ch.active;  // JTC 가 새 goal 을 받으면 이것을 대체한다
    }
    ch.active.reset();
    const uint64_t gen = ++ch.gen;
    ch.busy = true;
    ch.streaming = stream;
    ch.cancel_requested = false;
    if (stream) {
      ch.stream_time = std::chrono::steady_clock::now();
    }
    ch.upstream_goal = upstream;
    const std::string how = upstream ? "action" : stream ? (replace ? "stream (교체)" : "stream") : "topic";
    // 스트림은 5 Hz 로 들어오므로 accept 이벤트는 남기지 않는다 (reject·stop 은 남김)
    if (!stream) {
      event(ch.name, "accept", how, summarize(goal.trajectory), summarize(goal.trajectory));
    }
    auto opts = rclcpp_action::Client<FollowJT>::SendGoalOptions();
    opts.goal_response_callback = [this, &ch, gen](GoalHandleClient::SharedPtr handle) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (gen != ch.gen) {  // 이미 다음 걸음으로 교체됨
          if (handle) {
            if (estop_latched_) {
              ch.downstream->async_cancel_goal(handle);
            } else {
              ch.superseded = handle;
            }
          }
          return;
        }
        if (!handle) {
          if (ch.superseded) {  // 새 걸음이 거부되면 직전 걸음도 멈춘다 (busy 가 풀린 채 움직이지 않게)
            ch.downstream->async_cancel_goal(ch.superseded);
            ch.superseded.reset();
          }
          finish(ch, false, "컨트롤러가 goal 거부");
          return;
        }
        ch.active = handle;
        if (estop_latched_ || ch.cancel_requested) {
          ch.downstream->async_cancel_goal(handle);
        }
      };
    opts.feedback_callback = [this, &ch](GoalHandleClient::SharedPtr,
      const std::shared_ptr<const FollowJT::Feedback> fb) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (ch.upstream_goal && ch.upstream_goal->is_active()) {
          ch.upstream_goal->publish_feedback(std::make_shared<FollowJT::Feedback>(*fb));
        }
      };
    opts.result_callback = [this, &ch, gen](const GoalHandleClient::WrappedResult & r) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (gen != ch.gen) {  // 교체된 걸음의 결과 (JTC 가 대체) — 채널 상태는 최신 goal 이 가진다
          if (ch.superseded && ch.superseded->get_goal_id() == r.goal_id) {
            ch.superseded.reset();
          }
          return;
        }
        const bool ok = r.code == rclcpp_action::ResultCode::SUCCEEDED;
        std::string msg = ok ? "완료" : r.code == rclcpp_action::ResultCode::CANCELED ? "취소됨" : "컨트롤러 abort";
        if (r.result && !r.result->error_string.empty()) {
          msg += ": " + r.result->error_string;
        }
        finish(ch, ok, msg, r.result, r.code == rclcpp_action::ResultCode::CANCELED);
      };
    ch.pending = ch.downstream->async_send_goal(goal, opts);
  }

  // 호출 전 mutex_ 잠금
  void finish(Channel & ch, bool ok, const std::string & msg,
    FollowJT::Result::SharedPtr result = nullptr, bool canceled = false)
  {
    auto res = result ? std::make_shared<FollowJT::Result>(*result) : std::make_shared<FollowJT::Result>();
    if (!ok && res->error_string.empty()) {
      res->error_string = msg;
    }
    if (ch.upstream_goal && ch.upstream_goal->is_active()) {
      if (ok) {
        ch.upstream_goal->succeed(res);
      } else if (canceled && ch.upstream_goal->is_canceling()) {
        ch.upstream_goal->canceled(res);
      } else {
        ch.upstream_goal->abort(res);
      }
    }
    if (!ok) {
      event(ch.name, "stop", msg, "", "");
    }
    ch.upstream_goal.reset();
    ch.active.reset();
    ch.busy = false;
    ch.streaming = false;
  }

  // 호출 전 mutex_ 잠금
  void abort_channel(Channel & ch, const std::string & why)
  {
    if (ch.active) {
      ch.downstream->async_cancel_goal(ch.active);  // JTC 는 취소 시 현재 위치를 유지한다
    }
    if (ch.superseded) {
      ch.downstream->async_cancel_goal(ch.superseded);
      ch.superseded.reset();
    }
    ch.streaming = false;  // 취소한 걸음을 스트림 끊김으로 다시 취소하지 않게
    if (ch.upstream_goal && ch.upstream_goal->is_active()) {
      auto res = std::make_shared<FollowJT::Result>();
      res->error_code = FollowJT::Result::INVALID_GOAL;
      res->error_string = why;
      ch.upstream_goal->abort(res);
    }
    ch.upstream_goal.reset();
    // busy 는 하위 result 콜백에서 해제
  }

  // 스트림이 끊기면 실행 중인 걸음을 취소해 현재 위치에 멈춘다 (JTC 는 취소 시 현재 위치 유지)
  void stream_tick()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (Channel * ch : {&arm_, &gripper_}) {
      const double since = std::chrono::duration<double>(std::chrono::steady_clock::now() - ch->stream_time).count();
      if (ch->busy && ch->streaming && since > stream_timeout_) {
        ch->streaming = false;  // 다음 스트림 걸음은 이 취소가 끝난 뒤에 받는다
        ch->cancel_requested = true;  // 아직 응답 전이면 goal_response 에서 취소
        event(ch->name, "stop", "연속 명령이 " + std::to_string(stream_timeout_).substr(0, 4) +
          " s 넘게 끊김 → 현재 위치에서 정지", "", "");
        abort_channel(*ch, "stream timeout");
      }
    }
  }

  void publish_status()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    recycle_interfaces::msg::SafetyStatus s;
    s.header.stamp = now();
    s.estop_latched = estop_latched_;
    s.heartbeat_ok = heartbeat_ok();
    s.joint_state_ok = (now() - joint_state_time_).seconds() <= joint_state_timeout_;
    s.arm_busy = arm_.busy || gripper_.busy;
    s.last_reason = last_reason_;
    status_->publish(s);
  }

  std::mutex mutex_;
  BaseLimits base_limits_;
  double base_timeout_, heartbeat_timeout_, joint_state_timeout_, keepout_margin_;
  bool require_heartbeat_;
  bool stream_enabled_ = false;
  double stream_min_first_ = 0.2, stream_timeout_ = 0.5, stream_min_period_ = 0.1;
  std::vector<std::string> keepout_links_;
  std::optional<Twist2D> base_request_;
  rclcpp::Time base_request_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time heartbeat_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time joint_state_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_base_tick_{0, 0, RCL_ROS_TIME};
  Twist2D base_last_;
  std::string base_state_;
  bool estop_latched_ = false;
  std::string last_reason_;
  recycle_kinematics::JointValues joints_now_;
  std::unique_ptr<recycle_kinematics::RobotModel> model_;
  std::unique_ptr<recycle_kinematics::ArmKinematics> arm_kin_;
  std::unique_ptr<recycle_kinematics::KeepOut> keepout_;
  Channel arm_, gripper_;

  rclcpp::Publisher<recycle_interfaces::msg::SafetyEvent>::SharedPtr events_;
  rclcpp::Publisher<recycle_interfaces::msg::SafetyStatus>::SharedPtr status_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr base_out_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr base_in_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_;
  rclcpp::TimerBase::SharedPtr base_timer_, status_timer_, stream_timer_;
};

}  // namespace recycle_safety_gate

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<recycle_safety_gate::SafetyGate>());
  rclcpp::shutdown();
  return 0;
}
