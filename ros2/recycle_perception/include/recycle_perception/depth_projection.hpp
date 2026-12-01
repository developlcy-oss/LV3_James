// 깊이 ROI 중앙값과 핀홀 역투영. ROS 메시지에 의존하지 않는 순수 계산 (gtest 대상).
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace recycle_perception
{

struct Intrinsics
{
  double fx{0.0}, fy{0.0}, cx{0.0}, cy{0.0};
  bool valid() const { return fx > 0.0 && fy > 0.0; }
};

// 깊이 이미지 한 장을 가리키는 뷰 (복사 없음). 16UC1 = mm, 32FC1 = m.
struct DepthView
{
  enum class Encoding { U16_MM, F32_M };
  const std::uint8_t * data{nullptr};
  int width{0};
  int height{0};
  std::size_t step{0};  // 행 바이트 수
  Encoding encoding{Encoding::U16_MM};
  double mm_to_m{0.001};  // U16 단위 환산 (realsense depth_scale 이 1 mm 가 아닐 때 바꿈)

  // 픽셀 깊이 [m]. 0·NaN·음수는 무효 → 0 반환
  double at(int u, int v) const;
};

// sensor_msgs/Image.encoding → Encoding. 지원 안 하면 nullopt.
std::optional<DepthView::Encoding> parse_depth_encoding(const std::string & encoding);

// 픽셀 좌표 bbox (중심·크기). vision_msgs/BoundingBox2D 와 같은 표현
struct BBox
{
  double cu{0.0}, cv{0.0}, w{0.0}, h{0.0};
};

struct RoiDepth
{
  bool ok{false};          // 아래 조건을 모두 통과
  double depth_m{0.0};     // 유효 픽셀 깊이 중앙값
  double valid_ratio{0.0};  // 유효 픽셀 / ROI 픽셀
  int roi_pixels{0};
  std::string reason;      // ok=false 일 때 이유
};

struct RoiParams
{
  double roi_scale{0.5};       // bbox 중앙에서 쓰는 비율 (폭·높이 각각)
  double min_valid_ratio{0.2};
  double min_depth_m{0.2};
  double max_depth_m{3.0};
};

// bbox 중앙 roi_scale 영역(이미지 경계로 자름)의 유효 깊이 중앙값.
// 유효 = 유한 & > 0. 유효 비율 < min_valid_ratio 또는 중앙값이 [min, max] 밖이면 ok=false.
RoiDepth roi_median_depth(const DepthView & depth, const BBox & box, const RoiParams & p);

struct Point3
{
  double x{0.0}, y{0.0}, z{0.0};
};

// 카메라 원점에서 p 를 지나는 시선 방향으로 distance 만큼 더 민 점 (표면 → 물체 중심 보정)
Point3 push_along_ray(const Point3 & p, double distance);

// 광학 좌표계(x 오른쪽, y 아래, z 앞) 역투영
Point3 backproject(double u, double v, double z, const Intrinsics & k);

}  // namespace recycle_perception
