// tools/analysis/test_analysis.py 와 같은 검증을 C++ 구현에 대해 한다.
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "recycle_kinematics/arm_kinematics.hpp"

using recycle_kinematics::ArmKinematics;
using recycle_kinematics::JointValues;
using recycle_kinematics::RobotModel;
using recycle_kinematics::kArmJoints;

class Kinematics : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { model = new RobotModel(RobotModel::from_urdf_file(TEST_URDF)); }
  static void TearDownTestSuite() { delete model; }
  static RobotModel * model;
};
RobotModel * Kinematics::model = nullptr;

TEST_F(Kinematics, LimitsMatchPinnedMain)
{
  // 9fbf0c1 의 원래 한계 (미커밋 확장 아님)
  EXPECT_NEAR(*model->joint("joint1").lower, -M_PI * 0.9, 1e-9);
  EXPECT_NEAR(*model->joint("joint2").lower, -M_PI * 0.57, 1e-9);
  EXPECT_NEAR(*model->joint("joint2").upper, M_PI * 0.5, 1e-9);
  EXPECT_NEAR(*model->joint("joint3").lower, -M_PI * 0.3, 1e-9);
  EXPECT_NEAR(*model->joint("joint3").upper, M_PI * 0.44, 1e-9);
  EXPECT_NEAR(*model->joint("joint4").lower, -M_PI * 0.57, 1e-9);
  EXPECT_NEAR(*model->joint("joint4").upper, M_PI * 0.65, 1e-9);
}

TEST_F(Kinematics, LinkLengthsMatchSimTeacher)
{
  ArmKinematics arm(*model);
  EXPECT_TRUE(arm.a.isApprox(Eigen::Vector2d(0.024, 0.128)));
  EXPECT_TRUE(arm.b.isApprox(Eigen::Vector2d(0.124, 0.0)));
  EXPECT_TRUE(arm.c.isApprox(Eigen::Vector2d(0.126, 0.0)));
}

TEST_F(Kinematics, RoundTripRandom)
{
  ArmKinematics arm(*model);
  std::mt19937 rng(1);
  for (int n = 0; n < 2000; ++n) {
    JointValues q;
    for (const auto & name : kArmJoints) {
      const auto & j = model->joint(name);
      q[name] = std::uniform_real_distribution<double>(*j.lower, *j.upper)(rng);
    }
    const auto t = model->fk("base_footprint", "end_effector_link", q);
    const Eigen::Vector3d tool = t.linear().col(0);
    const double pitch = std::atan2(-tool.z(), std::hypot(tool.x(), tool.y()));
    bool found = false;
    for (const auto & sol : arm.solve(t.translation(), pitch, 0.0, false)) {
      double worst = 0;
      for (size_t i = 0; i < 4; ++i) {
        worst = std::max(worst, std::abs(std::remainder(sol.q[i] - q[kArmJoints[i]], 2 * M_PI)));
      }
      found |= worst < 1e-6;
    }
    ASSERT_TRUE(found) << "sample " << n;
  }
}

TEST_F(Kinematics, SolutionsRespectMargin)
{
  ArmKinematics arm(*model);
  for (double x = -0.3; x <= 0.4; x += 0.05) {
    for (const auto & sol : arm.solve({x, 0.2, 0.03}, M_PI / 2, 0.05)) {
      EXPECT_TRUE(model->within_limits(sol.values(), 0.05));
      EXPECT_LT(sol.position_error, 1e-4);
    }
  }
}

TEST_F(Kinematics, FarPointUnreachable)
{
  ArmKinematics arm(*model);
  EXPECT_TRUE(arm.solve({1.0, 0.0, 0.03}, M_PI / 2).empty());
}

TEST_F(Kinematics, FingerGapFromUrdf)
{
  EXPECT_NEAR(recycle_kinematics::finger_gap(*model, -0.010), 0.022, 1e-9);
  EXPECT_NEAR(recycle_kinematics::finger_gap(*model, 0.019), 0.080, 1e-9);
}

TEST_F(Kinematics, KeepOutContainsBase)
{
  recycle_kinematics::KeepOut keep(*model, {"base_link", "camera_link"}, 0.0);
  EXPECT_EQ(keep.hit({-0.05, 0.0, 0.05}), "base_link");
  EXPECT_EQ(keep.hit({0.5, 0.0, 0.05}), "");
}
