#include "spline_fixture.h"

namespace tgh {
TEST(Solver, half_space_projection) {
  auto seed = uniform({{-3,0},{-2,0},{-1,0},{2,1},{2.1,-2},{3,-3},{4,-4}});
  const auto support = assemble(seed, {Cell{{Plane{Vec(4,4), 4}}},Cell{},Cell{},Cell{}});
  ASSERT_TRUE(support.ok) << support.reason;
  auto result = solveSpatial(seed, support, deadline());
  ASSERT_TRUE(result.ok) << result.reason;
  const Vec p = result.spline.points.at(3);
  EXPECT_NEAR(1.0, p.x(), 2e-6);
  EXPECT_NEAR(0.0, p.y(), 2e-6);
  EXPECT_LT(p.sum(), 1.0);
  EXPECT_NEAR(2.0, (p - Vec(2,1)).squaredNorm(), 5e-6);
  for (size_t i = 0; i < seed.points.size(); ++i)
    if (i != 3) EXPECT_EQ(seed.points[i], result.spline.points[i]);
}

TEST(Solver, shared_support) {
  const auto s = uniform({{.1,0},{.2,0},{.3,0},{1,0},{2.1,0},{2.2,0},{2.3,0}});
  const auto conflict = [](const Spline&, std::vector<Cell>& cells) {
    cells = {strip(0,1), Cell{}, Cell{}, strip(2,3)};
    return true;
  };
  auto r = optimize(s, Vehicle{}, 0, conflict, true, deadline());
  EXPECT_FALSE(r.ok);
  EXPECT_TRUE(r.spline.points.empty());
}

TEST(Solver, valid_support) {
  auto s = uniform({{0,0},{.1,0},{.2,0},{.3,0},{.4,0}});
  s.knots = {-3,-2,-1,0,0.4,1.5,2,3,4};
  const auto corr = [](const Spline&, std::vector<Cell>& cells) {
    cells.assign(2, strip(-1, 1));
    return true;
  };
  auto r = optimize(s, Vehicle{}, 0, corr, false, deadline());
  ASSERT_TRUE(r.ok) << r.reason;
  EXPECT_EQ(s.knots, r.spline.knots);
  EXPECT_EQ(5u, r.spline.yaw.size());
}

TEST(Solver, vehicle_bounds) {
  auto s = uniform({{0,0},{.1,0},{.2,0},{.3,0},{.4,0},{.5,0},{.6,0}});
  ASSERT_TRUE(optimize(s, Vehicle{}, 0, openMap, false, deadline()).ok);
  const auto throws = [](const Spline&, std::vector<Cell>&) -> bool {
    throw std::runtime_error("fault injection");
  };
  const auto stale = optimize(s, Vehicle{}, 0, throws, false, deadline());
  EXPECT_FALSE(stale.ok);
  EXPECT_TRUE(stale.spline.points.empty());
  const auto late = optimize(s, Vehicle{}, 0, openMap, true, std::chrono::steady_clock::now());
  EXPECT_FALSE(late.ok);
  EXPECT_TRUE(late.spline.yaw.empty());
  s.points[3].x() = NAN;
  EXPECT_FALSE(optimize(s, Vehicle{}, 0, openMap, false, deadline()).ok);
}
TEST(Solver, rebuilds_after_projection) {
  auto s = uniform({{0,0},{.1,0},{.2,0},{.6,0},{.4,0},{.5,0},{.6,0}});
  int calls = 0;
  auto changed = [&](const Spline& path, std::vector<Cell>& cells) {
    ++calls;
    cells = {strip(-1,0.31),Cell{},Cell{},Cell{}};
    return path.points[3].x() > .31;
  };
  auto result = optimize(s, Vehicle{}, 0, changed, false, deadline());
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(2, calls);
}
}  // namespace tgh
