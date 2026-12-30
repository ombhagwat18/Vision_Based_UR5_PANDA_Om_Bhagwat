#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "panda_drawer/pattern_generator.hpp"

using panda_drawer::generateOutline;
using panda_drawer::generatePath;

TEST(PatternGenerator, ClosedShapesReturnToStart)
{
  for (const std::string name : {"CIRCLE", "SQUARE", "TRIANGLE", "STAR"}) {
    const auto pts = generatePath(name, 0.15, 0.4, 0.008);
    ASSERT_GT(pts.size(), 10u) << name;
    EXPECT_NEAR(pts.front().x, pts.back().x, 1e-9) << name;
    EXPECT_NEAR(pts.front().y, pts.back().y, 1e-9) << name;
  }
}

TEST(PatternGenerator, ZigzagIsOpenAndCentred)
{
  const auto pts = generateOutline("zigzag", 0.18, 0.0);
  EXPECT_NEAR(pts.front().x, -0.09, 1e-9);
  EXPECT_NEAR(pts.back().x, 0.09, 1e-9);
}

TEST(PatternGenerator, SquareHasRequestedSide)
{
  const auto pts = generateOutline("SQUARE", 0.12, 0.0);
  double min_x = 1e9, max_x = -1e9;
  for (const auto & p : pts) {
    min_x = std::min(min_x, p.x);
    max_x = std::max(max_x, p.x);
  }
  EXPECT_NEAR(max_x - min_x, 0.12, 1e-9);
}

TEST(PatternGenerator, ResampledPointsAreAtMostSpacingApart)
{
  const auto pts = generatePath("CIRCLE", 0.2, 0.0, 0.008);
  for (std::size_t i = 1; i < pts.size(); ++i) {
    EXPECT_LE(std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y), 0.008 + 1e-9);
  }
}

TEST(PatternGenerator, UnknownPatternThrows)
{
  EXPECT_THROW(generateOutline("HEXAGON", 0.1, 0.0), std::invalid_argument);
  EXPECT_FALSE(panda_drawer::isSupportedPattern("HEXAGON"));
  EXPECT_TRUE(panda_drawer::isSupportedPattern("star"));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}