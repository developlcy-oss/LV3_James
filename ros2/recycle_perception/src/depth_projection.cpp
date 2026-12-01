#include "recycle_perception/depth_projection.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace recycle_perception
{

double DepthView::at(int u, int v) const
{
  const std::uint8_t * row = data + static_cast<std::size_t>(v) * step;
  if (encoding == Encoding::U16_MM) {
    std::uint16_t d;
    std::memcpy(&d, row + static_cast<std::size_t>(u) * sizeof(d), sizeof(d));
    return d == 0 ? 0.0 : d * mm_to_m;
  }
  float d;
  std::memcpy(&d, row + static_cast<std::size_t>(u) * sizeof(d), sizeof(d));
  return (std::isfinite(d) && d > 0.0f) ? static_cast<double>(d) : 0.0;
}

std::optional<DepthView::Encoding> parse_depth_encoding(const std::string & encoding)
{
  if (encoding == "16UC1" || encoding == "mono16") {
    return DepthView::Encoding::U16_MM;
  }
  if (encoding == "32FC1") {
    return DepthView::Encoding::F32_M;
  }
  return std::nullopt;
}

RoiDepth roi_median_depth(const DepthView & depth, const BBox & box, const RoiParams & p)
{
  RoiDepth r;
  if (depth.data == nullptr || depth.width <= 0 || depth.height <= 0) {
    r.reason = "빈 깊이 이미지";
    return r;
  }
  const double hw = 0.5 * box.w * p.roi_scale, hh = 0.5 * box.h * p.roi_scale;
  // 픽셀 i 는 [i, i+1) 를 덮는다고 보고 ROI 와 겹치는 픽셀을 고른다
  const int u0 = std::max(0, static_cast<int>(std::floor(box.cu - hw)));
  const int v0 = std::max(0, static_cast<int>(std::floor(box.cv - hh)));
  const int u1 = std::min(depth.width, static_cast<int>(std::ceil(box.cu + hw)));
  const int v1 = std::min(depth.height, static_cast<int>(std::ceil(box.cv + hh)));
  if (u1 <= u0 || v1 <= v0) {
    r.reason = "ROI 가 이미지 밖이거나 비어 있음";
    return r;
  }
  r.roi_pixels = (u1 - u0) * (v1 - v0);
  std::vector<double> vals;
  vals.reserve(static_cast<std::size_t>(r.roi_pixels));
  for (int v = v0; v < v1; ++v) {
    for (int u = u0; u < u1; ++u) {
      const double d = depth.at(u, v);
      if (d > 0.0) {
        vals.push_back(d);
      }
    }
  }
  r.valid_ratio = static_cast<double>(vals.size()) / r.roi_pixels;
  if (vals.empty() || r.valid_ratio < p.min_valid_ratio) {
    r.reason = "유효 깊이 비율 부족";
    return r;
  }
  // 중앙값 (짝수 개면 가운데 두 값 평균)
  const std::size_t n = vals.size(), mid = n / 2;
  std::nth_element(vals.begin(), vals.begin() + mid, vals.end());
  double med = vals[mid];
  if (n % 2 == 0) {
    med = 0.5 * (med + *std::max_element(vals.begin(), vals.begin() + mid));
  }
  r.depth_m = med;
  if (med < p.min_depth_m || med > p.max_depth_m) {
    r.reason = "깊이가 허용 범위 밖";
    return r;
  }
  r.ok = true;
  return r;
}

Point3 backproject(double u, double v, double z, const Intrinsics & k)
{
  return {(u - k.cx) * z / k.fx, (v - k.cy) * z / k.fy, z};
}

Point3 push_along_ray(const Point3 & p, double distance)
{
  const double n = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
  if (n < 1e-9) {
    return p;
  }
  const double f = (n + distance) / n;
  return {p.x * f, p.y * f, p.z * f};
}

}  // namespace recycle_perception
