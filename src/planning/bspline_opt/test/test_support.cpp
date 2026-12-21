#include "spline_fixture.h"

namespace tgh {
TEST(Support, valid_support) {
  auto s = uniform({{0,0}, {.1,0}, {.2,0}, {.3,0}, {.4,0}});
  s.knots = {-3,-2,-1,0,0.4,1.5,2,3,4};
  const auto a = assemble(s, {strip(-1,1), strip(-2,2)});
  ASSERT_TRUE(a.ok) << a.reason;
  ASSERT_EQ(2u, a.spans.size());
  EXPECT_EQ((std::array<size_t,4>{0,1,2,3}), a.spans[0].support);
  EXPECT_EQ((std::array<size_t,4>{1,2,3,4}), a.spans[1].support);
  EXPECT_DOUBLE_EQ(0.4, a.spans[0].end);
  EXPECT_DOUBLE_EQ(0.4, a.spans[1].begin);
  EXPECT_DOUBLE_EQ(1.5, a.spans[1].end);
  EXPECT_EQ(2u, a.limits.front().size());
  EXPECT_EQ(4u, a.limits[1].size());
  EXPECT_EQ(2u, a.limits.back().size());
}

TEST(Support, shared_support) {
  auto s = uniform({{0.5,0}, {.5,0}, {.5,0}, {1.5,0}, {2.5,0}});
  EXPECT_FALSE(assemble(s, {strip(0,1), strip(2,3)}).ok);
  s.points[0].x() = 1.1;
  EXPECT_FALSE(assemble(s, {strip(0,1), strip(0,3)}).ok);
  // Only the free point 3 lies in both outer segments.
  auto free = uniform({{.1,0},{.2,0},{.3,0},{1,0},{2.1,0},{2.2,0},{2.3,0}});
  EXPECT_FALSE(assemble(free, {strip(0,1), Cell{}, Cell{}, strip(2,3)}).ok);
  EXPECT_TRUE(assemble(free, {strip(0,1), Cell{}, Cell{}, strip(.5,3)}).ok);
}

TEST(Support, skips_zero_span_and_checks_shape) {
  auto s = uniform({{0,0},{1,0},{2,0},{3,0},{4,0},{5,0}});
  s.knots[5] = s.knots[4];
  const std::vector<Cell> cells(2);
  auto a = assemble(s, cells);
  ASSERT_TRUE(a.ok) << a.reason;
  ASSERT_EQ(2u, a.spans.size());
  EXPECT_EQ(2u, a.spans[1].support[0]);
  EXPECT_FALSE(assemble(s, {Cell{}}).ok);
  EXPECT_FALSE(assemble(s, {Cell{}, Cell{{Plane{Vec::Zero(), 1}}}}).ok);
  s.knots[6] = 0.5;
  EXPECT_FALSE(assemble(s, cells).ok);
  s.knots[6] = NAN;
  EXPECT_FALSE(assemble(s, cells).ok);
  s.knots.pop_back();
  EXPECT_FALSE(assemble(s, cells).ok);
}
}  // namespace tgh
