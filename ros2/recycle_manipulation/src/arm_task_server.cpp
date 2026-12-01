// ArmTask 액션 서버. 궤적은 모두 Safety Gate 의 액션(/safety/arm, /safety/gripper)으로만 보낸다.
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "recycle_interfaces/action/arm_task.hpp"
#include "recycle_manipulation/arm_planner.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace recycle_manipulation
{

using ArmTask = recycle_interfaces::action::ArmTask;
using FollowJT = control_msgs::action::FollowJointTrajectory;
using ServerHandle = rclcpp_action::ServerGoalHandle<ArmTask>;
using ClientHandle = rclcpp_action::ClientGoalHandle<FollowJT>;
using recycle_kinematics::kArmJoints;
using namespace std::chrono_literals;

class ArmTaskServer : public rclcpp::Node
{
public:
  ArmTaskServer()
  : Node("arm_task_server")
  {
    auto & c = config_;
    c.carry = declare_parameter("carry_pose", c.carry);
    c.pregrasp_offset = declare_parameter("pregrasp_offset", c.pregrasp_offset);
    c.lift_height = declare_parameter("lift_height", c.lift_height);
    c.max_speed = declare_parameter("max_speed", c.max_speed);
    c.carry_speed = declare_parameter("carry_speed", c.carry_speed);
    c.min_segment_time = declare_parameter("min_segment_time", c.min_segment_time);
    c.limit_margin = declare_parameter("limit_margin", c.limit_margin);
    c.floor_clearance = declare_parameter("floor_clearance", c.floor_clearance);
    c.keepout_links = declare_parameter("keepout_links", c.keepout_links);
    c.keepout_margin = declare_parameter("keepout_margin", c.keepout_margin);
    base_frame_ = declare_parameter("base_frame", std::string("base_footprint"));
    open_position_ = declare_parameter("gripper.open_position", std::nan(""));
    close_position_ = declare_parameter("gripper.close_position", std::nan(""));
    gripper_time_ = declare_parameter("gripper.time", 1.5);
    empty_threshold_ = declare_parameter("gripper.empty_threshold", 0.004);
    width_tolerance_ = declare_parameter("gripper.width_tolerance", 0.008);  // 손가락 패드 두께 미실측 (todo #6)
    for (const auto & name : declare_parameter("place_poses", std::vector<std::string>{"drop"})) {
      place_[name] = declare_parameter("place." + name, std::vector<double>{0.0, 0.26, 0.20, 45.0});
    }

    group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions opts;
    opts.callback_group = group_;
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
          joints_[msg->name[i]] = msg->position[i];
        }
      }, opts);
    desc_sub_ = create_subscription<std_msgs::msg::String>(
      "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {load_model(msg->data);}, opts);
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    arm_client_ = rclcpp_action::create_client<FollowJT>(this,
        declare_parameter("arm_action", std::string("/safety/arm/follow_joint_trajectory")), group_);
    gripper_client_ = rclcpp_action::create_client<FollowJT>(this,
        declare_parameter("gripper_action", std::string("/safety/gripper/follow_joint_trajectory")), group_);
    server_ = rclcpp_action::create_server<ArmTask>(
      this, "/arm_task",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ArmTask::Goal> goal) {
        if (busy_.exchange(true)) {
          RCLCPP_WARN(get_logger(), "이미 작업 중이라 %s 거부", goal->task.c_str());
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<ServerHandle>) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (active_) {
          active_client_->async_cancel_goal(active_);
        }
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<ServerHandle> handle) {
        std::thread([this, handle]() {execute(handle);}).detach();
      },
      rcl_action_server_get_default_options(), group_);
  }

private:
  void load_model(const std::string & xml)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    try {
      model_ = std::make_unique<recycle_kinematics::RobotModel>(
        recycle_kinematics::RobotModel::from_urdf_string(xml));
      planner_ = std::make_unique<ArmPlanner>(*model_, config_);
      const auto & g = model_->joint("gripper_left_joint");
      if (std::isnan(open_position_)) {open_position_ = *g.upper - 0.001;}
      if (std::isnan(close_position_)) {close_position_ = *g.lower + 0.001;}
      gripper_lower_ = *g.lower;
      recycle_kinematics::JointValues carry;
      for (size_t i = 0; i < kArmJoints.size(); ++i) {
        carry[kArmJoints[i]] = config_.carry[i];
      }
      for (const auto & [name, p] : place_) {  // 시작 때 놓기 자세가 가능한지 확인
        std::string why = "값은 [x, y, z, pitch_deg] 4개";
        if (p.size() != 4 || !planner_->best_ik({p[0], p[1], p[2]}, p[3] * M_PI / 180.0, carry, &why)) {
          RCLCPP_ERROR(get_logger(), "place.%s 자세 불가: %s", name.c_str(), why.c_str());
        }
      }
      RCLCPP_INFO(get_logger(), "팔 모델 준비. 그리퍼 열기 %.4f / 닫기 %.4f m", open_position_, close_position_);
    } catch (const std::exception & e) {
      planner_.reset();
      RCLCPP_ERROR(get_logger(), "robot_description 처리 실패: %s", e.what());
    }
  }

  std::optional<recycle_kinematics::JointValues> current()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    recycle_kinematics::JointValues q;
    for (const auto & name : kArmJoints) {
      if (!joints_.count(name)) {
        return std::nullopt;
      }
      q[name] = joints_.at(name);
    }
    return q;
  }

  // 궤적 하나를 Gate 로 보내고 끝날 때까지 기다린다. 빈 문자열 = 성공
  // stages: (시작 시각 [s], 이름). 궤적 진행에 맞춰 feedback 으로 알린다
  std::string run(rclcpp_action::Client<FollowJT>::SharedPtr client, const FollowJT::Goal & goal,
    double duration, const std::shared_ptr<ServerHandle> & handle,
    const std::vector<std::pair<double, std::string>> & stages = {})
  {
    if (!client->wait_for_action_server(2s)) {
      return "Safety Gate 액션 서버 없음";
    }
    auto goal_future = client->async_send_goal(goal);
    if (goal_future.wait_for(3s) != std::future_status::ready || !goal_future.get()) {
      return "Safety Gate 가 궤적을 거부 (/safety/events 확인)";
    }
    auto gh = goal_future.get();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      active_ = gh;
      active_client_ = client;
    }
    auto result_future = client->async_get_result(gh);
    // 궤적 시간은 컨트롤러가 ROS 시계로 잰다 → 기다리는 시간도 ROS 시계 (시뮬레이션은 실시간보다 느릴 수 있음)
    const rclcpp::Time started = now();
    size_t next_stage = 0;
    while (result_future.wait_for(50ms) != std::future_status::ready) {
      const double elapsed = (now() - started).seconds();
      while (next_stage < stages.size() && elapsed >= stages[next_stage].first) {
        feedback(handle, stages[next_stage++].second);
      }
      if (handle->is_canceling()) {
        client->async_cancel_goal(gh);
      }
      if (elapsed > duration + 5.0) {
        client->async_cancel_goal(gh);
        return "궤적 시간 초과";
      }
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      active_.reset();
    }
    const auto r = result_future.get();
    if (r.code != rclcpp_action::ResultCode::SUCCEEDED) {
      return "궤적 실패: " + (r.result ? r.result->error_string : std::string("결과 없음"));
    }
    return {};
  }

  std::string move(const std::vector<Waypoint> & wps, const std::shared_ptr<ServerHandle> & handle)
  {
    FollowJT::Goal goal;
    goal.trajectory.joint_names.assign(kArmJoints.begin(), kArmJoints.end());
    double t = 0.0;
    std::vector<std::pair<double, std::string>> stages;
    for (const auto & wp : wps) {
      stages.emplace_back(t, wp.label);  // 이 점을 향해 움직이기 시작하는 시각
      t += wp.duration;
      trajectory_msgs::msg::JointTrajectoryPoint p;
      for (const auto & name : kArmJoints) {
        p.positions.push_back(wp.joints.at(name));
      }
      p.time_from_start = rclcpp::Duration::from_seconds(t);
      goal.trajectory.points.push_back(p);
    }
    return run(arm_client_, goal, t, handle, stages);
  }

  std::string gripper(double position, const std::shared_ptr<ServerHandle> & handle)
  {
    FollowJT::Goal goal;
    goal.trajectory.joint_names = {"gripper_left_joint"};
    trajectory_msgs::msg::JointTrajectoryPoint p;
    p.positions = {position};
    p.time_from_start = rclcpp::Duration::from_seconds(gripper_time_);
    goal.trajectory.points.push_back(p);
    return run(gripper_client_, goal, gripper_time_, handle);
  }

  void feedback(const std::shared_ptr<ServerHandle> & handle, const std::string & stage)
  {
    auto fb = std::make_shared<ArmTask::Feedback>();
    fb->stage = stage;
    handle->publish_feedback(fb);
  }

  void execute(const std::shared_ptr<ServerHandle> handle)
  {
    auto result = std::make_shared<ArmTask::Result>();
    auto done = [&](bool ok, const std::string & msg) {
        result->success = ok;
        result->message = msg;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          result->gripper_position = joints_.count("gripper_left_joint") ? joints_.at("gripper_left_joint") : NAN;
        }
        if (handle->is_canceling()) {
          handle->canceled(result);
        } else if (ok) {
          handle->succeed(result);
        } else {
          handle->abort(result);
        }
        if (ok) {
          RCLCPP_INFO(get_logger(), "%s 성공: %s", handle->get_goal()->task.c_str(), msg.c_str());
        } else {
          RCLCPP_WARN(get_logger(), "%s 실패: %s", handle->get_goal()->task.c_str(), msg.c_str());
        }
        busy_ = false;
      };
    const auto goal = handle->get_goal();
    if (!planner_) {
      return done(false, "robot_description 미수신");
    }
    auto q = current();
    if (!q) {
      return done(false, "joint_states 없음");
    }

    std::string err;
    if (goal->task == ArmTask::Goal::HOME || goal->task == ArmTask::Goal::CARRY) {
      err = move(planner_->plan_carry(*q, goal->task == ArmTask::Goal::HOME ?
        std::optional<double>(0.0) : std::nullopt), handle);
      return done(err.empty(), err.empty() ? "운반 자세" : err);
    }

    Eigen::Vector3d target;
    double pitch = goal->approach_pitch_rad;
    if (goal->task == ArmTask::Goal::PICK) {
      geometry_msgs::msg::PointStamped in = goal->target, out;
      in.header.stamp = rclcpp::Time(0, 0, get_clock()->get_clock_type());  // 최신 TF
      try {
        out = tf_buffer_->transform(in, base_frame_, tf2::durationFromSec(0.5));
      } catch (const tf2::TransformException & e) {
        return done(false, std::string("TF 변환 실패: ") + e.what());
      }
      target << out.point.x, out.point.y, out.point.z;
    } else if (goal->task == ArmTask::Goal::PLACE) {
      auto it = place_.find(goal->place_pose.empty() ? "drop" : goal->place_pose);
      if (it == place_.end() || it->second.size() != 4) {
        return done(false, "정의되지 않은 place_pose: " + goal->place_pose);
      }
      target << it->second[0], it->second[1], it->second[2];
      pitch = it->second[3] * M_PI / 180.0;
    } else {
      return done(false, "알 수 없는 task: " + goal->task);
    }

    if (goal->task == ArmTask::Goal::PICK && goal->grasp_depth_m > 0.0) {
      // 물체를 손가락 안쪽 깊이 넣는다: EE 목표를 접근 방향(joint1 축에서 바깥, 아래로 pitch)으로 민다
      const Eigen::Vector3d j1 = planner_->kinematics().joint1_origin();
      Eigen::Vector2d radial(target.x() - j1.x(), target.y() - j1.y());
      radial = radial.norm() > 1e-6 ? radial.normalized() : Eigen::Vector2d(1, 0);
      target += goal->grasp_depth_m * Eigen::Vector3d(radial.x() * std::cos(pitch), radial.y() * std::cos(pitch),
        -std::sin(pitch));
    }
    const Plan plan = goal->task == ArmTask::Goal::PICK ?
      planner_->plan_pick(*q, target, pitch) : planner_->plan_place(*q, target, pitch);
    if (!plan.ok()) {
      return done(false, plan.error);
    }
    if (goal->task == ArmTask::Goal::PICK) {
      feedback(handle, "open");
      if (!(err = gripper(open_position_, handle)).empty()) {return done(false, "그리퍼 열기: " + err);}
      if (!(err = move(plan.approach, handle)).empty()) {return done(false, err);}
      feedback(handle, "close");
      if (!(err = gripper(close_position_, handle)).empty()) {
        // 물체에 막혀 목표까지 못 닫으면 컨트롤러가 abort 할 수 있다 → 위치로 판단
        RCLCPP_INFO(get_logger(), "그리퍼 닫기 결과: %s (위치로 판정)", err.c_str());
      }
      std::this_thread::sleep_for(300ms);
      if (gripper_still_open()) {
        // 닫기 명령이 Gate·컨트롤러에서 거부되면 열린 채로 남는다. 폭 판정만으로는 "쥠" 으로 보이므로 따로 막는다
        move(plan.retreat, handle);
        return done(false, "그리퍼가 닫히지 않음" + (err.empty() ? std::string() : " (" + err + ")"));
      }
      if (empty_hand(goal->object_width_m, goal->grasp_depth_m, "닫은 뒤")) {
        move(plan.retreat, handle);
        return done(false, "빈손 (그리퍼가 끝까지 닫힘)");
      }
      if (!(err = move(plan.retreat, handle)).empty()) {return done(false, err);}
      // 들어 올리는 동안 미끄러져 빠지는 경우가 있다 (Isaac: 운반 중 떨어뜨림을 성공으로 보고)
      std::this_thread::sleep_for(300ms);
      return empty_hand(goal->object_width_m, goal->grasp_depth_m, "들어 올린 뒤") ?
             done(false, "들어 올린 뒤 빈손 (물체가 빠짐)") : done(true, "집음");
    }
    // PLACE: 운반 중 떨어뜨렸으면 놓을 것이 없다 (물체 폭을 줄 때만 검사)
    if (goal->object_width_m > 0.0 && empty_hand(goal->object_width_m, goal->grasp_depth_m, "놓기 전")) {
      return done(false, "운반 중 떨어뜨림 (놓기 전 빈손)");
    }
    if (!(err = move(plan.approach, handle)).empty()) {return done(false, err);}
    feedback(handle, "release");
    if (!(err = gripper(open_position_, handle)).empty()) {return done(false, "그리퍼 열기: " + err);}
    if (!(err = move(plan.retreat, handle)).empty()) {return done(false, err);}
    done(true, "놓음");
  }

  // 닫으라고 했는데 아직 거의 열린 위치인가 (열기·닫기 거리의 10 % 안)
  bool gripper_still_open()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!joints_.count("gripper_left_joint")) {
      return false;  // 관절 값이 없으면 empty_hand 가 빈손으로 판정한다
    }
    return joints_.at("gripper_left_joint") >= open_position_ - 0.1 * (open_position_ - close_position_);
  }

  // 그리퍼가 비었나. 물체 폭을 알면 손가락 안쪽 간격이 폭보다 많이 작을 때, 모르면 끝까지 닫혔을 때
  bool empty_hand(double width, double depth, const char * when)
  {
    double grip;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      grip = joints_.count("gripper_left_joint") ? joints_.at("gripper_left_joint") : gripper_lower_;
    }
    if (width <= 0.0 || !model_) {
      return grip <= gripper_lower_ + empty_threshold_;
    }
    // 손가락 부위별 안쪽 면 (관절 프레임 간격 대비, gripper_left_palm.stl 측정):
    //   손끝 패드 +8 mm, 중간(파지 깊이 ≈3 cm) −6 mm, 뿌리 블록(≈4.4 cm) −24 mm
    const double face = depth >= 0.04 ? -0.024 : depth >= 0.02 ? -0.006 : 0.008;
    const double gap = recycle_kinematics::finger_gap(*model_, grip) + face;
    RCLCPP_INFO(get_logger(), "%s 손가락 안쪽 간격 %.1f mm (물체 %.1f mm, 깊이 %.0f mm)", when, gap * 1000,
      width * 1000, depth * 1000);
    return gap < width - width_tolerance_;
  }

  PlannerConfig config_;
  std::string base_frame_;
  double open_position_, close_position_, gripper_time_, empty_threshold_, gripper_lower_ = -0.01;
  double width_tolerance_ = 0.008;
  std::map<std::string, std::vector<double>> place_;
  std::mutex mutex_;
  std::atomic<bool> busy_{false};
  recycle_kinematics::JointValues joints_;
  std::unique_ptr<recycle_kinematics::RobotModel> model_;
  std::unique_ptr<ArmPlanner> planner_;
  ClientHandle::SharedPtr active_;
  rclcpp_action::Client<FollowJT>::SharedPtr active_client_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr desc_sub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Client<FollowJT>::SharedPtr arm_client_, gripper_client_;
  rclcpp_action::Server<ArmTask>::SharedPtr server_;
};

}  // namespace recycle_manipulation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<recycle_manipulation::ArmTaskServer>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
