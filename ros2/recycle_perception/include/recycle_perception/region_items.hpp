// 알려진 영역(받침대 윗면, 수거함 바닥) 위로 솟은 깊이 점을 모아 물품을 찾고 높이로 분류한다.
// 학습 모델 없이 동작한다. ROS 메시지에 의존하지 않는다 (gtest 대상).
#pragma once

#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>

namespace recycle_perception
{

// 지도(map) 기준 직사각형 영역. 받침대: 윗면 높이 surface_z. 수거함: 바닥 높이.
struct Region
{
  std::string name;   // 예: Space1, BinCan
  std::string kind;   // stand | bin
  double cx{0.0}, cy{0.0}, yaw{0.0};
  double half_x{0.1}, half_y{0.1};
  double surface_z{0.0};
};

// 높이 [lo, hi) → 클래스
struct HeightClass
{
  std::string name;
  double lo{0.0}, hi{0.0};
  double center_offset{0.0};  // 보이는 면 → 물체 중심 (시선 수평 방향으로) [m]
};

struct RegionParams
{
  double edge_margin{0.008};   // 영역 가장자리 안쪽만 [m]
  double min_height{0.015};    // 윗면에서 이만큼 위의 점만 [m]
  double max_height{0.40};
  int min_points{25};
  double top_percentile{0.95};  // 높이 = 이 백분위 점 높이 − surface_z (튀는 점 제외)
};

struct RegionItem
{
  std::string region;
  std::string kind;
  std::string class_name;  // 높이 구간에 없으면 "unknown"
  Eigen::Vector3d center;  // map 기준 (z = 물체 높이의 절반 + surface_z)
  double height{0.0};
  double width{0.0};       // 보이는 점의 수평 폭 (시선에 수직)
  int points{0};
};

// 영역별로 점을 모으는 누적기. 한 프레임마다 새로 만든다.
class RegionAccumulator
{
public:
  RegionAccumulator(std::vector<Region> regions, RegionParams params);
  // p: map 기준 점. 어느 영역 위에 있으면 그 영역에 넣는다.
  void add(const Eigen::Vector3d & p);
  // camera: map 기준 카메라 위치 (보이는 면 → 중심 보정 방향)
  std::vector<RegionItem> items(const std::vector<HeightClass> & classes, const Eigen::Vector3d & camera) const;

private:
  std::vector<Region> regions_;
  RegionParams p_;
  std::vector<std::vector<Eigen::Vector3d>> points_;
};

// "이름:종류:cx,cy,yaw_deg,half_x,half_y,surface_z" → Region
std::optional<Region> parse_region(const std::string & spec);
// "클래스:lo:hi[:center_offset]" → HeightClass
std::optional<HeightClass> parse_height_class(const std::string & spec);

}  // namespace recycle_perception
