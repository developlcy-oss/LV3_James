#include "recycle_perception/region_items.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace recycle_perception
{

RegionAccumulator::RegionAccumulator(std::vector<Region> regions, RegionParams params)
: regions_(std::move(regions)), p_(params), points_(regions_.size())
{
}

void RegionAccumulator::add(const Eigen::Vector3d & p)
{
  for (size_t i = 0; i < regions_.size(); ++i) {
    const Region & r = regions_[i];
    const double dz = p.z() - r.surface_z;
    if (dz < p_.min_height || dz > p_.max_height) {
      continue;
    }
    const double c = std::cos(r.yaw), s = std::sin(r.yaw);
    const double dx = p.x() - r.cx, dy = p.y() - r.cy;
    const double lx = c * dx + s * dy, ly = -s * dx + c * dy;
    if (std::abs(lx) <= r.half_x - p_.edge_margin && std::abs(ly) <= r.half_y - p_.edge_margin) {
      points_[i].push_back(p);
      return;
    }
  }
}

std::vector<RegionItem> RegionAccumulator::items(
  const std::vector<HeightClass> & classes, const Eigen::Vector3d & camera) const
{
  std::vector<RegionItem> out;
  for (size_t i = 0; i < regions_.size(); ++i) {
    const auto & pts = points_[i];
    if (static_cast<int>(pts.size()) < p_.min_points) {
      continue;
    }
    const Region & r = regions_[i];
    std::vector<double> zs;
    zs.reserve(pts.size());
    Eigen::Vector2d mean = Eigen::Vector2d::Zero();
    for (const auto & p : pts) {
      zs.push_back(p.z());
      mean += p.head<2>();
    }
    mean /= static_cast<double>(pts.size());
    const size_t k = std::min(zs.size() - 1, static_cast<size_t>(p_.top_percentile * (zs.size() - 1)));
    std::nth_element(zs.begin(), zs.begin() + static_cast<long>(k), zs.end());
    const double height = zs[k] - r.surface_z;

    // 시선(카메라 → 물체) 수평 방향과 그에 수직인 방향
    Eigen::Vector2d view = mean - camera.head<2>();
    if (view.norm() < 1e-6) {
      view = Eigen::Vector2d(1.0, 0.0);
    }
    view.normalize();
    const Eigen::Vector2d side(-view.y(), view.x());
    double lo = 1e9, hi = -1e9;
    for (const auto & p : pts) {
      const double t = side.dot(p.head<2>());
      lo = std::min(lo, t);
      hi = std::max(hi, t);
    }

    RegionItem it;
    it.region = r.name;
    it.kind = r.kind;
    it.class_name = "unknown";
    it.height = height;
    it.width = hi - lo;
    it.points = static_cast<int>(pts.size());
    double offset = 0.0;
    for (const auto & c : classes) {
      if (height >= c.lo && height < c.hi) {
        it.class_name = c.name;
        offset = c.center_offset;
        break;
      }
    }
    // 수평 중심: 보이는 면의 가로 중간 + 시선 방향으로 offset (보이는 면은 물체 앞쪽)
    const double mid = (lo + hi) / 2.0;
    const Eigen::Vector2d on_side = mean + side * (mid - side.dot(mean));
    const Eigen::Vector2d c2 = on_side + view * offset;
    it.center = Eigen::Vector3d(c2.x(), c2.y(), r.surface_z + height / 2.0);
    out.push_back(it);
  }
  return out;
}

std::optional<Region> parse_region(const std::string & spec)
{
  // 이름:종류:cx,cy,yaw_deg,half_x,half_y,surface_z
  const auto a = spec.find(':');
  const auto b = a == std::string::npos ? std::string::npos : spec.find(':', a + 1);
  if (b == std::string::npos) {
    return std::nullopt;
  }
  Region r;
  r.name = spec.substr(0, a);
  r.kind = spec.substr(a + 1, b - a - 1);
  std::stringstream ss(spec.substr(b + 1));
  std::vector<double> v;
  std::string tok;
  while (std::getline(ss, tok, ',')) {
    try {
      v.push_back(std::stod(tok));
    } catch (const std::exception &) {
      return std::nullopt;
    }
  }
  if (v.size() != 6 || r.name.empty() || (r.kind != "stand" && r.kind != "bin")) {
    return std::nullopt;
  }
  r.cx = v[0];
  r.cy = v[1];
  r.yaw = v[2] * M_PI / 180.0;
  r.half_x = v[3];
  r.half_y = v[4];
  r.surface_z = v[5];
  return r;
}

std::optional<HeightClass> parse_height_class(const std::string & spec)
{
  std::stringstream ss(spec);
  std::vector<std::string> parts;
  std::string tok;
  while (std::getline(ss, tok, ':')) {
    parts.push_back(tok);
  }
  if (parts.size() < 3 || parts.size() > 4 || parts[0].empty()) {
    return std::nullopt;
  }
  try {
    HeightClass c{parts[0], std::stod(parts[1]), std::stod(parts[2]), parts.size() == 4 ? std::stod(parts[3]) : 0.0};
    return c.hi > c.lo ? std::optional<HeightClass>(c) : std::nullopt;
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

}  // namespace recycle_perception
