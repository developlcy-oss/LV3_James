#include "recycle_kinematics/robot_model.hpp"

#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include <urdf/model.hpp>

namespace recycle_kinematics
{
namespace
{

Eigen::Isometry3d to_eigen(const urdf::Pose & pose)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() << pose.position.x, pose.position.y, pose.position.z;
  t.linear() = Eigen::Quaterniond(
    pose.rotation.w, pose.rotation.x, pose.rotation.y, pose.rotation.z).toRotationMatrix();
  return t;
}

std::string type_name(int type)
{
  switch (type) {
    case urdf::Joint::REVOLUTE: return "revolute";
    case urdf::Joint::CONTINUOUS: return "continuous";
    case urdf::Joint::PRISMATIC: return "prismatic";
    case urdf::Joint::FIXED: return "fixed";
    default: return "unsupported";
  }
}

}  // namespace

Eigen::Isometry3d Joint::motion(double q) const
{
  Eigen::Isometry3d m = Eigen::Isometry3d::Identity();
  if (type == "revolute" || type == "continuous") {
    m.linear() = Eigen::AngleAxisd(q, axis.normalized()).toRotationMatrix();
  } else if (type == "prismatic") {
    m.translation() = axis.normalized() * q;
  }
  return m;
}

RobotModel RobotModel::from_urdf_string(const std::string & xml)
{
  urdf::Model urdf;
  if (!urdf.initString(xml)) {
    throw std::runtime_error("URDF 파싱 실패");
  }
  RobotModel model;
  for (const auto & [name, j] : urdf.joints_) {
    Joint joint;
    joint.name = name;
    joint.type = type_name(j->type);
    if (joint.type == "unsupported") {
      throw std::runtime_error("지원하지 않는 관절 타입: " + name);
    }
    joint.parent = j->parent_link_name;
    joint.child = j->child_link_name;
    joint.origin = to_eigen(j->parent_to_joint_origin_transform);
    joint.axis << j->axis.x, j->axis.y, j->axis.z;
    if (j->limits && (joint.type == "revolute" || joint.type == "prismatic")) {
      joint.lower = j->limits->lower;
      joint.upper = j->limits->upper;
    }
    if (j->limits && j->limits->velocity > 0) {
      joint.velocity = j->limits->velocity;
    }
    if (j->mimic) {
      joint.mimic = j->mimic->joint_name;
      joint.mimic_multiplier = j->mimic->multiplier;
      joint.mimic_offset = j->mimic->offset;
    }
    model.joints_[name] = joint;
  }
  for (const auto & [name, link] : urdf.links_) {
    for (const auto & col : link->collision_array) {
      if (!col || !col->geometry || col->geometry->type != urdf::Geometry::BOX) {
        continue;
      }
      auto box = std::static_pointer_cast<urdf::Box>(col->geometry);
      model.boxes_.push_back({name, Eigen::Vector3d(box->dim.x, box->dim.y, box->dim.z), to_eigen(col->origin)});
    }
  }
  return model;
}

RobotModel RobotModel::from_urdf_file(const std::string & path)
{
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("URDF 파일을 열 수 없음: " + path);
  }
  std::stringstream ss;
  ss << in.rdbuf();
  return from_urdf_string(ss.str());
}

const Joint & RobotModel::joint(const std::string & name) const
{
  auto it = joints_.find(name);
  if (it == joints_.end()) {
    throw std::runtime_error("URDF 에 관절이 없음: " + name);
  }
  return it->second;
}

std::vector<const Joint *> RobotModel::chain(const std::string & base, const std::string & tip) const
{
  std::vector<const Joint *> out;
  std::string link = tip;
  while (link != base) {
    const Joint * parent = nullptr;
    for (const auto & [name, j] : joints_) {
      if (j.child == link) {
        parent = &j;
        break;
      }
    }
    if (!parent) {
      throw std::runtime_error(tip + " 은(는) " + base + " 의 자손이 아님");
    }
    out.push_back(parent);
    link = parent->parent;
  }
  return {out.rbegin(), out.rend()};
}

Eigen::Isometry3d RobotModel::fk(const std::string & base, const std::string & tip, const JointValues & q) const
{
  auto value = [&q](const std::string & name) {
      auto it = q.find(name);
      return it == q.end() ? 0.0 : it->second;
    };
  Eigen::Isometry3d m = Eigen::Isometry3d::Identity();
  for (const Joint * j : chain(base, tip)) {
    double v = j->mimic.empty() ? value(j->name) : value(j->mimic) * j->mimic_multiplier + j->mimic_offset;
    m = m * j->origin * j->motion(v);
  }
  return m;
}

bool RobotModel::within_limits(const JointValues & q, double margin) const
{
  for (const auto & [name, v] : q) {
    const Joint & j = joint(name);
    if (j.lower && v < *j.lower + margin - 1e-9) {
      return false;
    }
    if (j.upper && v > *j.upper - margin + 1e-9) {
      return false;
    }
  }
  return true;
}

KeepOut::KeepOut(
  const RobotModel & model, const std::vector<std::string> & links, double margin, const std::string & base)
{
  for (const auto & box : model.boxes()) {
    if (std::find(links.begin(), links.end(), box.link) == links.end()) {
      continue;
    }
    Eigen::Isometry3d t = model.fk(base, box.link) * box.origin;
    Eigen::Vector3d half = t.linear().cwiseAbs() * (box.size / 2.0);
    Eigen::Vector3d m = Eigen::Vector3d::Constant(margin);
    boxes_.push_back({box.link, t.translation() - half - m, t.translation() + half + m});
  }
}

std::string KeepOut::hit(const Eigen::Vector3d & p, double radius) const
{
  for (const auto & b : boxes_) {
    if ((p.array() >= b.lo.array() - radius).all() && (p.array() <= b.hi.array() + radius).all()) {
      return b.link;
    }
  }
  return {};
}

}  // namespace recycle_kinematics
