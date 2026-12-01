#include <gtest/gtest.h>

#include <cmath>

#include "recycle_manipulation/arm_planner.hpp"

using namespace recycle_manipulation;
using recycle_kinematics::RobotModel;
using recycle_kinematics::kArmJoints;

class Planner : public ::testing::Test
{
protected:
  void SetUp() override
  {
    model = std::make_unique<RobotModel>(RobotModel::from_urdf_file(TEST_URDF));
    planner = std::make_unique<ArmPlanner>(*model, PlannerConfig{});
  }
  void expect_valid(const std::vector<Waypoint> & wps, JointValues from)
  {
    for (const auto & wp : wps) {
      EXPECT_TRUE(model->within_limits(wp.joints, planner->config().limit_margin)) << wp.label;
      for (const auto & name : kArmJoints) {
        EXPECT_LE(std::abs(wp.joints.at(name) - from.at(name)) / wp.duration,
          planner->config().max_speed + 1e-9) << wp.label << " " << name;
      }
      from = wp.joints;
    }
  }
  std::unique_ptr<RobotModel> model;
  std::unique_ptr<ArmPlanner> planner;
  JointValues home{{"joint1", 0.0}, {"joint2", -1.0}, {"joint3", 0.7}, {"joint4", 0.3}};
};

TEST_F(Planner, PickBesideRobotTopDown)
{
  // reach_fov 분석에서 집을 수 있는 차체 옆 지점 (누운 캔 높이)
  const Eigen::Vector3d target(0.0, 0.21, 0.033);
  auto plan = planner->plan_pick(home, target, M_PI / 2);
  ASSERT_TRUE(plan.ok()) << plan.error;
  ASSERT_GE(plan.approach.size(), 6u);
  EXPECT_EQ(plan.approach[0].label, "fold");
  EXPECT_EQ(plan.approach[1].label, "turn");
  // 돌기 구간에서는 joint1 만 움직인다
  for (const auto & name : {"joint2", "joint3", "joint4"}) {
    EXPECT_DOUBLE_EQ(plan.approach[1].joints.at(name), plan.approach[0].joints.at(name));
  }
  const auto & grasp = plan.approach.back();
  EXPECT_EQ(grasp.label, "grasp");
  const auto t = model->fk("base_footprint", "end_effector_link", grasp.joints);
  EXPECT_LT((t.translation() - target).norm(), 1e-4);
  // pregrasp 는 위에 (수직 파지), 내려가는 중간점은 같은 수직선 위
  const Waypoint * pre = nullptr;
  for (const auto & wp : plan.approach) {
    if (wp.label == "pregrasp") {pre = &wp;}
  }
  ASSERT_NE(pre, nullptr);
  const auto tp = model->fk("base_footprint", "end_effector_link", pre->joints);
  EXPECT_NEAR(tp.translation().z(), target.z() + planner->config().pregrasp_offset, 1e-4);
  for (const auto & wp : plan.approach) {
    if (wp.label == "descend") {
      const auto td = model->fk("base_footprint", "end_effector_link", wp.joints).translation();
      EXPECT_NEAR(td.x(), target.x(), 1e-3);
      EXPECT_NEAR(td.y(), target.y(), 1e-3);
    }
  }
  expect_valid(plan.approach, home);
  expect_valid(plan.retreat, grasp.joints);
  EXPECT_EQ(plan.retreat.back().label, "carry");
}

TEST_F(Planner, PlaceDefaultDrop)
{
  auto plan = planner->plan_place(home, {0.0, 0.26, 0.20}, M_PI / 4);
  ASSERT_TRUE(plan.ok()) << plan.error;
  expect_valid(plan.approach, home);
}

TEST_F(Planner, UnreachableExplains)
{
  auto plan = planner->plan_pick(home, {0.6, 0.0, 0.03}, M_PI / 2);
  EXPECT_FALSE(plan.ok());
  EXPECT_NE(plan.error.find("IK"), std::string::npos) << plan.error;
}

TEST_F(Planner, RejectsGraspInsideCamera)
{
  // 카메라 바로 앞 위쪽: IK 는 되더라도 충돌 근사로 막혀야 한다
  auto plan = planner->plan_pick(home, {0.12, 0.0, 0.09}, M_PI / 2);
  EXPECT_FALSE(plan.ok());
}

TEST_F(Planner, CarryFromFoldedRestOutsideLimits)
{
  // 실제 휴식 자세 (9fbf0c1 한계 밖). 운반 자세로 펴는 계획 자체는 한계 안의 점만 쓴다
  JointValues rest{{"joint1", 0.0}, {"joint2", -2.06}, {"joint3", 1.54}, {"joint4", -1.84}};
  auto wps = planner->plan_carry(rest, 0.0);
  ASSERT_EQ(wps.size(), 2u);
  for (const auto & wp : wps) {
    EXPECT_TRUE(model->within_limits(wp.joints, planner->config().limit_margin));
  }
}

TEST_F(Planner, LiftFallsBackWhenHighPointUnreachable)
{
  // 시뮬레이션에서 실제로 실패했던 점: 차체 옆 뒤쪽 낮은 곳 (8 cm 위로는 IK 불가)
  auto plan = planner->plan_pick(home, {-0.089, 0.238, 0.033}, M_PI / 2);
  ASSERT_TRUE(plan.ok()) << plan.error;
  EXPECT_EQ(plan.retreat.front().label, "lift");
  const auto t = model->fk("base_footprint", "end_effector_link", plan.retreat.front().joints).translation();
  EXPECT_GE(t.z(), 0.033 + 0.045 - 1e-4);
}
