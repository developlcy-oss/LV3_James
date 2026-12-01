#include <gtest/gtest.h>

#include <cmath>

#include "recycle_perception/region_items.hpp"

using namespace recycle_perception;

namespace
{
// 받침대 (발제 공간1 과 같은 치수) 와 높이 클래스
Region stand()
{
  return *parse_region("Space1:stand:0.7,5.65,0,0.1025,0.1025,0.07");
}
std::vector<HeightClass> classes()
{
  return {*parse_height_class("carton:0.06:0.115:0.024"), *parse_height_class("can:0.115:0.17:0.017"),
    *parse_height_class("pet:0.17:0.30:0.021")};
}
// 카메라 쪽(−X)에서 본 세운 원기둥의 앞쪽 반면 점
void cylinder_front(RegionAccumulator & acc, double cx, double cy, double r, double z0, double h)
{
  for (double z = z0 + 0.005; z <= z0 + h; z += 0.005) {
    for (double a = M_PI / 2; a <= 3 * M_PI / 2; a += 0.1) {
      acc.add({cx + r * std::cos(a), cy + r * std::sin(a), z});
    }
  }
}
}  // namespace

TEST(Region, ParseRejectsBadSpecs)
{
  EXPECT_FALSE(parse_region("Space1:stand:0.7,5.65"));
  EXPECT_FALSE(parse_region("Space1:shelf:0.7,5.65,0,0.1,0.1,0.07"));
  EXPECT_FALSE(parse_height_class("can:0.2:0.1"));
  EXPECT_TRUE(parse_height_class("can:0.115:0.17"));
}

TEST(Region, ClassifiesCanByHeightAndFindsCenter)
{
  RegionAccumulator acc({stand()}, RegionParams{});
  cylinder_front(acc, 0.72, 5.66, 0.0265, 0.07, 0.134);  // 슬림 캔
  const auto items = acc.items(classes(), {0.0, 5.66, 0.09});
  ASSERT_EQ(items.size(), 1u);
  EXPECT_EQ(items[0].class_name, "can");
  EXPECT_NEAR(items[0].height, 0.134, 0.01);
  EXPECT_NEAR(items[0].center.x(), 0.72, 0.008);  // 보이는 면 → 중심 보정
  EXPECT_NEAR(items[0].center.y(), 5.66, 0.005);
  EXPECT_NEAR(items[0].width, 0.053, 0.006);
}

TEST(Region, PetAndCartonHeights)
{
  RegionAccumulator a({stand()}, RegionParams{});
  cylinder_front(a, 0.7, 5.65, 0.0325, 0.07, 0.21);
  EXPECT_EQ(a.items(classes(), {0.0, 5.65, 0.09})[0].class_name, "pet");
  RegionAccumulator b({stand()}, RegionParams{});
  cylinder_front(b, 0.7, 5.65, 0.0275, 0.07, 0.095);
  EXPECT_EQ(b.items(classes(), {0.0, 5.65, 0.09})[0].class_name, "carton");
}

TEST(Region, IgnoresStandTopFloorAndOutside)
{
  RegionAccumulator acc({stand()}, RegionParams{});
  for (double x = 0.6; x < 0.8; x += 0.005) {
    acc.add({x, 5.65, 0.071});  // 받침대 윗면
    acc.add({x, 5.65, 0.0});    // 바닥
    acc.add({x + 0.5, 5.65, 0.15});  // 영역 밖
  }
  EXPECT_TRUE(acc.items(classes(), {0.0, 5.65, 0.09}).empty());
}

TEST(Region, RotatedRegion)
{
  Region r = *parse_region("Space2:stand:3.73,5.5,-90,0.1025,0.1025,0.07");
  RegionAccumulator acc({r}, RegionParams{});
  cylinder_front(acc, 3.70, 5.48, 0.0265, 0.07, 0.134);
  EXPECT_EQ(acc.items(classes(), {3.7, 4.9, 0.09}).size(), 1u);
}
