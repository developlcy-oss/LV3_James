// ROI 깊이 중앙값과 역투영 테스트
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "recycle_perception/depth_projection.hpp"

using recycle_perception::BBox;
using recycle_perception::DepthView;
using recycle_perception::Intrinsics;
using recycle_perception::RoiParams;
using recycle_perception::backproject;
using recycle_perception::parse_depth_encoding;
using recycle_perception::roi_median_depth;

namespace
{

struct U16Img
{
  int w, h;
  std::vector<std::uint16_t> px;
  U16Img(int w_, int h_, std::uint16_t fill) : w(w_), h(h_), px(w_ * h_, fill) {}
  void set(int u, int v, std::uint16_t d) { px[v * w + u] = d; }
  DepthView view() const
  {
    return {reinterpret_cast<const std::uint8_t *>(px.data()), w, h, w * sizeof(std::uint16_t),
      DepthView::Encoding::U16_MM, 0.001};
  }
};

}  // namespace

TEST(Encoding, Parse)
{
  EXPECT_EQ(parse_depth_encoding("16UC1"), DepthView::Encoding::U16_MM);
  EXPECT_EQ(parse_depth_encoding("32FC1"), DepthView::Encoding::F32_M);
  EXPECT_FALSE(parse_depth_encoding("rgb8").has_value());
}

TEST(RoiMedian, UniformU16)
{
  U16Img img(100, 80, 1000);
  const auto r = roi_median_depth(img.view(), BBox{50, 40, 20, 12}, RoiParams{});
  ASSERT_TRUE(r.ok) << r.reason;
  EXPECT_DOUBLE_EQ(r.depth_m, 1.0);
  EXPECT_DOUBLE_EQ(r.valid_ratio, 1.0);
  EXPECT_EQ(r.roi_pixels, 10 * 6);  // 중앙 50% → 10x6
}

TEST(RoiMedian, OnlyCenterRegionUsed)
{
  // bbox 40x40 의 바깥 테두리는 배경(2.5 m), 중앙 20x20 만 물체(0.8 m)
  U16Img img(100, 100, 2500);
  for (int v = 40; v < 60; ++v) {
    for (int u = 40; u < 60; ++u) {
      img.set(u, v, 800);
    }
  }
  const auto r = roi_median_depth(img.view(), BBox{50, 50, 40, 40}, RoiParams{});
  ASSERT_TRUE(r.ok);
  EXPECT_NEAR(r.depth_m, 0.8, 1e-9);
}

TEST(RoiMedian, ZerosIgnoredAndMedianRobust)
{
  U16Img img(10, 10, 0);
  // ROI = 중앙 4x4 (bbox 8x8, scale 0.5) = u,v ∈ [3,7)
  const std::uint16_t vals[] = {1000, 1000, 1000, 1000, 1000, 9000};  // 이상치 하나
  int i = 0;
  for (int u = 3; u < 7 && i < 6; ++u) {
    img.set(u, 3, vals[i++]);
  }
  for (int u = 3; u < 5; ++u) {
    img.set(u, 4, vals[i++]);
  }
  const auto r = roi_median_depth(img.view(), BBox{5, 5, 8, 8}, RoiParams{});
  EXPECT_EQ(r.roi_pixels, 16);
  EXPECT_NEAR(r.valid_ratio, 6.0 / 16.0, 1e-12);
  ASSERT_TRUE(r.ok);
  EXPECT_DOUBLE_EQ(r.depth_m, 1.0);
}

TEST(RoiMedian, EvenCountAveragesMiddle)
{
  U16Img img(2, 1, 0);
  img.set(0, 0, 1000);
  img.set(1, 0, 2000);
  RoiParams p;
  p.roi_scale = 1.0;
  const auto r = roi_median_depth(img.view(), BBox{1, 0.5, 2, 1}, p);
  ASSERT_TRUE(r.ok);
  EXPECT_DOUBLE_EQ(r.depth_m, 1.5);
}

TEST(RoiMedian, LowValidRatioRejected)
{
  U16Img img(10, 10, 0);
  img.set(5, 5, 1000);  // 16 픽셀 중 1 개 → 6%
  const auto r = roi_median_depth(img.view(), BBox{5, 5, 8, 8}, RoiParams{});
  EXPECT_FALSE(r.ok);
  EXPECT_NEAR(r.valid_ratio, 1.0 / 16.0, 1e-12);
}

TEST(RoiMedian, OutOfRangeRejected)
{
  U16Img near(20, 20, 150), far(20, 20, 3500);
  EXPECT_FALSE(roi_median_depth(near.view(), BBox{10, 10, 8, 8}, RoiParams{}).ok);
  const auto r = roi_median_depth(far.view(), BBox{10, 10, 8, 8}, RoiParams{});
  EXPECT_FALSE(r.ok);
  EXPECT_DOUBLE_EQ(r.depth_m, 3.5);
}

TEST(RoiMedian, ClampedAtBorderAndOutside)
{
  U16Img img(20, 20, 1200);
  // bbox 가 왼쪽 위 모서리에 걸침 → ROI 는 [0,4)x[0,4) 로 잘림
  const auto r = roi_median_depth(img.view(), BBox{0, 0, 16, 16}, RoiParams{});
  ASSERT_TRUE(r.ok);
  EXPECT_EQ(r.roi_pixels, 16);
  // 완전히 밖
  EXPECT_FALSE(roi_median_depth(img.view(), BBox{-50, -50, 10, 10}, RoiParams{}).ok);
  EXPECT_FALSE(roi_median_depth(img.view(), BBox{10, 10, 0, 0}, RoiParams{}).ok);
}

TEST(RoiMedian, Float32WithNaN)
{
  const int w = 10, h = 10;
  std::vector<float> px(w * h, 1.25f);
  px[5 * w + 5] = std::numeric_limits<float>::quiet_NaN();
  px[4 * w + 4] = std::numeric_limits<float>::infinity();
  px[3 * w + 3] = -1.0f;
  const DepthView view{reinterpret_cast<const std::uint8_t *>(px.data()), w, h, w * sizeof(float),
    DepthView::Encoding::F32_M, 0.001};
  const auto r = roi_median_depth(view, BBox{5, 5, 8, 8}, RoiParams{});
  ASSERT_TRUE(r.ok);
  EXPECT_NEAR(r.valid_ratio, 13.0 / 16.0, 1e-12);
  EXPECT_FLOAT_EQ(static_cast<float>(r.depth_m), 1.25f);
}

TEST(RoiMedian, RowPaddingStep)
{
  // step 이 width*2 보다 큰 경우 (행 끝 패딩)
  const int w = 4, h = 4, stride = 6;  // uint16 6 개/행
  std::vector<std::uint16_t> px(stride * h, 0);
  for (int v = 0; v < h; ++v) {
    for (int u = 0; u < w; ++u) {
      px[v * stride + u] = 700;
    }
  }
  const DepthView view{reinterpret_cast<const std::uint8_t *>(px.data()), w, h,
    stride * sizeof(std::uint16_t), DepthView::Encoding::U16_MM, 0.001};
  RoiParams p;
  p.roi_scale = 1.0;
  const auto r = roi_median_depth(view, BBox{2, 2, 4, 4}, p);
  ASSERT_TRUE(r.ok);
  EXPECT_DOUBLE_EQ(r.valid_ratio, 1.0);
  EXPECT_DOUBLE_EQ(r.depth_m, 0.7);
}

TEST(Backproject, Pinhole)
{
  const Intrinsics k{600.0, 500.0, 320.0, 240.0};
  auto p = backproject(320.0, 240.0, 2.0, k);
  EXPECT_DOUBLE_EQ(p.x, 0.0);
  EXPECT_DOUBLE_EQ(p.y, 0.0);
  EXPECT_DOUBLE_EQ(p.z, 2.0);
  p = backproject(620.0, 140.0, 1.5, k);
  EXPECT_DOUBLE_EQ(p.x, 300.0 * 1.5 / 600.0);   // 오른쪽 +x
  EXPECT_DOUBLE_EQ(p.y, -100.0 * 1.5 / 500.0);  // 위쪽 -y
}

TEST(PushAlongRay, MovesAwayFromCamera)
{
  const recycle_perception::Point3 p{0.3, 0.0, 0.4};  // 0.5 m
  const recycle_perception::Point3 q = recycle_perception::push_along_ray(p, 0.05);
  EXPECT_NEAR(std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z), 0.55, 1e-12);
  EXPECT_NEAR(q.x / q.z, p.x / p.z, 1e-12);  // 같은 픽셀
}
