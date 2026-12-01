// config/mission.yaml 을 노드와 같은 방식으로 읽고, 각 클래스 grasp_cell 이 고정 커밋 URDF 에서
// IK 가능 + KeepOut 밖인지 검사한다 (노드 시작 시 검사와 같은 조건).
#include <gtest/gtest.h>

#include <cmath>

#include <rclcpp/rclcpp.hpp>

#include "recycle_mission/grasp_check.hpp"
#include "recycle_mission/mission_params.hpp"

using namespace recycle_mission;
namespace rk = recycle_kinematics;

class Config : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  static MissionParams load(const std::vector<std::string> & extra = {})
  {
    std::vector<std::string> args{"--ros-args", "--params-file", MISSION_YAML};
    for (const auto & a : extra) {
      args.push_back(a);
    }
    rclcpp::Node node("mission_manager", rclcpp::NodeOptions().arguments(args));
    return declare_and_load(node);
  }
};

TEST_F(Config, YamlLoadsWithConservativeSpeeds)
{
  const MissionParams p = load();
  ASSERT_EQ(p.classes.size(), 3u);
  EXPECT_LE(p.go.max_linear, 0.10);
  EXPECT_LE(p.go.max_angular, 0.5);
  EXPECT_LE(p.control_rate_hz, 50.0);
  EXPECT_NEAR(p.standoff_m, 0.55, 1e-9);
  EXPECT_NEAR(p.merge_radius_m, 0.10, 1e-9);
  for (const auto & c : p.classes) {
    EXPECT_TRUE(c.bin_pose.empty()) << c.name << ": bin_pose 는 측정 전이라 비워 둔다";
    EXPECT_EQ(c.place_pose, "drop");
  }
}

TEST_F(Config, GraspCellsReachable)
{
  const MissionParams p = load();
  const auto model = rk::RobotModel::from_urdf_file(TEST_URDF);
  const rk::ArmKinematics arm(model);
  const rk::KeepOut keep(model, {"base_link", "camera_link"}, p.keepout_margin_m);
  GraspCheckParams gp;
  gp.floor_clearance = p.floor_clearance_m;
  gp.limit_margin = p.ik_limit_margin_rad;
  gp.tolerance = p.grasp_check_tolerance_m;
  const double j1x = model.fk("base_footprint", "link2").translation().x();
  for (const auto & c : p.classes) {
    EXPECT_EQ(check_class_grasp(arm, keep, c, j1x, gp), "") << c.name;
  }
}

TEST_F(Config, GraspCheckRejectsBadCells)
{
  const auto model = rk::RobotModel::from_urdf_file(TEST_URDF);
  const rk::ArmKinematics arm(model);
  const rk::KeepOut keep(model, {"base_link", "camera_link"}, 0.02);
  GraspCheckParams gp;
  // 차체 안
  EXPECT_NE(check_grasp_cell(arm, keep, {-0.05, 0.0, 0.033}, M_PI / 2, 0.066, gp).find("base_link"), std::string::npos);
  // 너무 멂
  EXPECT_NE(check_grasp_cell(arm, keep, {0.6, 0.0, 0.033}, M_PI / 2, 0.066, gp), "");
  // 영역 경계 밖 (y 0.30 은 위 파지로 못 닿음)
  EXPECT_NE(check_grasp_cell(arm, keep, {-0.06, 0.30, 0.033}, M_PI / 2, 0.066, gp), "");
}

TEST_F(Config, ObjectEndMustClearBody)
{
  // 시뮬레이션에서 확인된 문제: 중심을 y=0.215 에 두면 페트(0.205 m) 로봇 쪽 끝이 차체·바퀴와 겹친다
  const auto model = rk::RobotModel::from_urdf_file(TEST_URDF);
  const rk::ArmKinematics arm(model);
  const rk::KeepOut keep(model, {"base_link", "camera_link"}, 0.025);
  GraspCheckParams gp;
  ClassParams pet;
  pet.grasp_cell = {-0.06, 0.215};
  pet.grasp_height_m = 0.033;
  pet.grasp_width_m = 0.065;
  pet.object_length_m = 0.205;
  EXPECT_NE(check_class_grasp(arm, keep, pet, -0.08, gp).find("끝"), std::string::npos);
  pet.grasp_cell = {-0.06, 0.27};
  pet.grasp_inward_m = 0.04;
  EXPECT_EQ(check_class_grasp(arm, keep, pet, -0.08, gp), "");
  const Vec2 g = grasp_point(pet, {-0.08, 0.0}, pet.grasp_cell);
  EXPECT_NEAR(std::hypot(g.x - pet.grasp_cell.x, g.y - pet.grasp_cell.y), 0.04, 1e-9);
  EXPECT_LT(g.y, pet.grasp_cell.y);
}

TEST_F(Config, BadParamsThrow)
{
  EXPECT_THROW(load({"-p", "max_linear_mps:=0.5"}), std::invalid_argument);
  EXPECT_THROW(load({"-p", "can.grasp_cell:=[0.1]"}), std::invalid_argument);
  EXPECT_THROW(load({"-p", "control_rate_hz:=100.0"}), std::invalid_argument);
  EXPECT_NO_THROW(load({"-p", "can.bin_pose:=[1.0, -0.5, 0.0]"}));
}
