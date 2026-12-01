// URDF 를 읽어 순기구학과 충돌 상자를 제공한다. 로봇 치수는 하드코딩하지 않는다.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>

namespace recycle_kinematics
{

struct Joint
{
  std::string name;
  std::string type;  // fixed | revolute | continuous | prismatic
  std::string parent;
  std::string child;
  Eigen::Isometry3d origin = Eigen::Isometry3d::Identity();
  Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
  std::optional<double> lower;
  std::optional<double> upper;
  std::optional<double> velocity;
  std::string mimic;  // 비어 있으면 mimic 아님
  double mimic_multiplier = 1.0;
  double mimic_offset = 0.0;

  bool movable() const { return type != "fixed"; }
  Eigen::Isometry3d motion(double q) const;
};

struct Box
{
  std::string link;
  Eigen::Vector3d size;
  Eigen::Isometry3d origin;  // link 기준
};

using JointValues = std::map<std::string, double>;

class RobotModel
{
public:
  static RobotModel from_urdf_string(const std::string & xml);
  static RobotModel from_urdf_file(const std::string & path);

  const Joint & joint(const std::string & name) const;
  bool has_joint(const std::string & name) const { return joints_.count(name) > 0; }
  const std::vector<Box> & boxes() const { return boxes_; }

  // base → tip 관절 순서. tip 이 base 의 자손이 아니면 std::runtime_error.
  std::vector<const Joint *> chain(const std::string & base, const std::string & tip) const;
  // q 에 없는 가동 관절은 0. mimic 관절은 원본 값으로 계산.
  Eigen::Isometry3d fk(const std::string & base, const std::string & tip, const JointValues & q = {}) const;
  bool within_limits(const JointValues & q, double margin = 0.0) const;

private:
  std::map<std::string, Joint> joints_;
  std::vector<Box> boxes_;
};

// base 기준 축정렬 상자 (URDF box 충돌형상 + margin). 링크 메시는 반영하지 않는 근사.
class KeepOut
{
public:
  KeepOut(const RobotModel & model, const std::vector<std::string> & links, double margin,
    const std::string & base = "base_footprint");
  // 적중한 상자의 링크 이름. 없으면 빈 문자열.
  std::string hit(const Eigen::Vector3d & p, double radius = 0.0) const;

  struct Aabb
  {
    std::string link;
    Eigen::Vector3d lo;
    Eigen::Vector3d hi;
  };
  const std::vector<Aabb> & boxes() const { return boxes_; }

private:
  std::vector<Aabb> boxes_;
};

}  // namespace recycle_kinematics
