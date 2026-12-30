#include "spline_fixture.h"

namespace tgh {
TEST(VehicleCheck, vehicle_bounds) {
  // On the first unit span v(0)=(1,0), a(0)=(0,2.1).
  const auto bend = uniform({{-1,1.05},{0,0},{1,1.05},{2,4.2}});
  Vehicle v;
  v.max_vel = 10;
  v.max_acc = 10;
  v.steering_rate = 100;
  EXPECT_FALSE(checkVehicle(bend, v, 0).ok);
  v.steering = std::atan(1.1);
  const auto checked = checkVehicle(bend, v, 0);
  ASSERT_TRUE(checked.ok);
  // The tracker evaluates a uniform cubic yaw, including at both ends.
  const auto& q = checked.yaw;
  ASSERT_EQ(4u, q.size());
  EXPECT_NEAR(0., (q[0]+4*q[1]+q[2])/6, 1e-10);
  EXPECT_NEAR(std::atan2(2.1,1.), (q[1]+4*q[2]+q[3])/6, 1e-10);
  v.steering_rate = 0.01;
  EXPECT_FALSE(checkVehicle(bend, v, 0).ok);
  v = Vehicle{};
  EXPECT_FALSE(checkVehicle(uniform({{0,0},{3,0},{6,0},{9,0}}), v, 0).ok);
  EXPECT_FALSE(checkVehicle(uniform({{0,0},{0,0},{2,0},{2,0}}), v, 0).ok);
  EXPECT_FALSE(checkVehicle(uniform({{0,0},{0,0},{NAN,0},{1,0}}), v, 0).ok);
}

TEST(VehicleCheck, interior_speed_peak) {
  // v(t)=1+6t(1-t) reaches 2.5 even though both endpoint speeds are 1.
  Vehicle v;
  v.max_acc = 7;
  auto s = uniform({{2,0},{0,0},{4,0},{2,0}});
  EXPECT_FALSE(checkVehicle(s, v, 0).ok);
  v.max_vel = 2.51;
  EXPECT_TRUE(checkVehicle(s, v, 0).ok);
}

TEST(VehicleCheck, interior_reversals) {
  // A forward-only car cannot change direction at an isolated zero.
  // v(t)=.5-t changes sign exactly at a subdivision boundary.
  const auto reverse = uniform({{0,0},{1,0},{1,0},{0,0}});
  EXPECT_FALSE(checkVehicle(reverse, Vehicle{}, 0).ok);
  // v(t)=(t-1/4)(t-3/8) is positive at both ends and in the middle.
  const auto twice = uniform({{0,0},{.40625,0},{.1875,0},{1.34375,0}});
  EXPECT_FALSE(checkVehicle(twice, Vehicle{}, 0).ok);
  // v(t)=(t-.5)^2 touches zero without a heading change.
  const auto touch = uniform({{0,0},{.75,0},{.5,0},{1.25,0}});
  EXPECT_TRUE(checkVehicle(touch, Vehicle{}, 0).ok);
}

TEST(VehicleCheck, steering_rate_during_departure) {
  // Two 200 ms accelerating spans from the fork rollout, with steering
  // steps of .125 rad. The second span's two rate terms partly cancel.
  for (double sign : {-1., 1.}) {
    const double a = sign*.24*std::tan(.125), b = a + sign*.336*std::tan(.25);
    const Vec p = Vec(.144,0) + .144*Vec(std::cos(a),std::sin(a));
    const Vec q = p + .192*Vec(std::cos(b),std::sin(b));
    auto s = uniform({{0,0}, {.048,0}, {.144,0}, p, q}, .2);
    Vehicle v;
    const auto legal = checkVehicle(s, v, 0.);
    EXPECT_TRUE(legal.ok) << legal.reason;
    // At t=0 the analytic rate is .5 * .72*sin(a) / (.2^2*.36^2).
    v.steering_rate = 2.;
    const auto excessive = checkVehicle(s, v, 0.);
    EXPECT_FALSE(excessive.ok);
    EXPECT_EQ("steering_rate", excessive.reason);
  }
}

TEST(VehicleCheck, interior_steering_rate_peak) {
  // v=(1,.8t) on [0,2] has zero jerk but nonconstant curvature. The
  // steering rate is below .22 at 0, 1, 2 s and exceeds .25 at .625 s.
  const auto s = uniform({{0,0}, {2,-1.6}, {4,0}, {6,4.8}}, 2.);
  Vehicle v;
  v.steering_rate = .24;
  const auto excess = checkVehicle(s, v, 0);
  EXPECT_FALSE(excess.ok);
  EXPECT_EQ("steering_rate", excess.reason);
  v.steering_rate = .27;
  EXPECT_TRUE(checkVehicle(s, v, 0).ok);
}

TEST(VehicleCheck, stationary_hold) {
  auto stop = uniform(std::vector<Vec>(6, Vec(1,2)), 0.5);
  auto r = optimize(stop, Vehicle{}, 1.7, openMap, false, deadline());
  ASSERT_TRUE(r.ok) << r.reason;
  ASSERT_EQ(stop.points.size(), r.spline.yaw.size());
  for (double a : r.spline.yaw) EXPECT_DOUBLE_EQ(1.7, a);
  EXPECT_EQ(stop.points, r.spline.points);
  auto resume = uniform({{0,0},{0,0},{0,0},{0,0},{.5,0},{1,0},{1,0},{1,0}});
  r = optimize(resume, Vehicle{}, 0, openMap, false, deadline());
  ASSERT_TRUE(r.ok) << r.reason;
  for (double a : r.spline.yaw) EXPECT_DOUBLE_EQ(0, a);
  EXPECT_FALSE(checkVehicle(resume, Vehicle{}, M_PI, deadline()).ok);
}
}  // namespace tgh
