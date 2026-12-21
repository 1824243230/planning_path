#include "spline_fixture.h"
#include <bspline/non_uniform_bspline.h>

namespace tgh {
TEST(Retime, valid_support) {
  auto s = uniform({{0,0},{.1,0},{.2,0},{.3,0},{.4,0}});
  s.knots = {-3,-2,-1,0,0.4,1.5,2,3,4};
  const auto r = optimize(s, Vehicle{}, 0, openMap, false, deadline());
  ASSERT_TRUE(r.ok) << r.reason;
  const auto& out = r.spline;
  const size_t n = out.points.size();
  Eigen::MatrixXd xy(n, 2);
  for (size_t i = 0; i < n; ++i) xy.row(i) = out.points[i].transpose();
  fast_planner::NonUniformBspline position(xy, 3, 1.0);
  Eigen::VectorXd knots = Eigen::Map<const Eigen::VectorXd>(out.knots.data(), out.knots.size());
  position.setKnot(knots);
  Eigen::MatrixXd angles = Eigen::Map<const Eigen::VectorXd>(out.yaw.data(), out.yaw.size());
  fast_planner::NonUniformBspline yaw(angles, 3, position.getTimeSum() / (out.yaw.size()-3));
  EXPECT_DOUBLE_EQ(1.5, position.getTimeSum());
  EXPECT_DOUBLE_EQ(1.5, yaw.getTimeSum());
  EXPECT_TRUE(yaw.evaluateDeBoorT(1.5).allFinite());
}

TEST(Retime, retime_conflict) {
  // A tight acceleration limit requires slowing the middle of a rest-to-rest move.
  const auto s = uniform({{0,0},{0,0},{0,0},{1,0},{2,0},{2,0},{2,0}});
  Vehicle v;
  v.max_acc = 0.16;
  int calls = 0;
  const auto rebuild = [&](const Spline& curve, std::vector<Cell>& cells) {
    ++calls;
    if (curve.knots[4] <= 4 && curve.knots[5] >= 3) return false;
    return openMap(curve, cells);
  };
  auto delayed = s;
  for (size_t i = 4; i < delayed.knots.size(); ++i) delayed.knots[i] += 1.5;
  // Replay the same passage at [1,2] then [2.5,3.5] against [3,4].
  ASSERT_TRUE(optimize(s, Vehicle{}, 0, rebuild, false, deadline()).ok);
  EXPECT_FALSE(optimize(delayed, Vehicle{}, 0, rebuild, false, deadline()).ok);
  calls = 0;
  auto r = optimize(s, v, 0, rebuild, false, deadline());
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(1, calls);
  calls = 0;
  r = optimize(s, v, 0, rebuild, true, deadline());
  EXPECT_FALSE(r.ok);
  EXPECT_TRUE(r.spline.points.empty());
  EXPECT_GE(calls, 2);
  EXPECT_LE(calls, 4);
  r = optimize(s, v, 0, openMap, true, deadline());
  ASSERT_TRUE(r.ok) << r.reason;
  EXPECT_GT(r.spline.knots[5], 3);
  EXPECT_EQ(r.spline.points.size(), r.spline.yaw.size());
  EXPECT_TRUE(checkVehicle(r.spline, v, 0).ok);
}

TEST(Retime, mode_guard) {
  Vehicle vehicle;
  vehicle.wheel_base = .7;
  vehicle.steering = 35.5 * M_PI / 180.0;
  EXPECT_NEAR(0.9813638061334352, vehicle.radius(), 1e-10);
  // A curve between the radii implied by 35 and 35.5 degrees.
  const double k = 1.01;
  auto s = uniform({{-1,.5*k},{0,0},{1,.5*k},{2,2*k}});
  EXPECT_TRUE(optimize(s, vehicle, 0, openMap, false, deadline()).ok);
  vehicle.steering = 35 * M_PI / 180.0;
  EXPECT_FALSE(optimize(s, vehicle, 0, openMap, false, deadline()).ok);
}
}  // namespace tgh
