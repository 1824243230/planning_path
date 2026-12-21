#include "control_fixture.h"

TEST_F(Control, brake_on_failure) {
  // The second, isolated controller's 0.5 m/s limit cannot be met from
  // 1 m/s within one 0.03 s MPC step. Force a genuine first-solve failure.
  std::vector<car_msgs::CarCmd> fault;
  auto sub = node.subscribe<car_msgs::CarCmd>("/fault/cmd", 100,
      [&](const car_msgs::CarCmd::ConstPtr& msg) { fault.push_back(*msg); });
  std::vector<int64_t> failed_ids;
  auto active_sub = node.subscribe<std_msgs::Int64>("/fault/active", 10,
      [&](const std_msgs::Int64::ConstPtr& msg) { failed_ids.push_back(msg->data); });
  auto path = node.advertise<plan_manage::Bspline>("/fault/plan", 1);
  for (int i = 0; i < 100 && (!sub.getNumPublishers() || !path.getNumSubscribers() ||
                              !active_sub.getNumPublishers()); ++i) pump();
  ASSERT_GT(path.getNumSubscribers(), 0u);
  ASSERT_GT(active_sub.getNumPublishers(), 0u);
  tick(15.00, 1.0);
  path.publish(line(30, 15.02));
  submit(line(30, 15.02, 1.5));
  tick(15.02, 1.0);
  ASSERT_FALSE(fault.empty());
  EXPECT_NEAR(fault.back().a, -1.2, 1e-6);
  ASSERT_FALSE(commands.empty());
  EXPECT_GT(commands.back().a, 0.0);
  EXPECT_EQ(state, "TRACK");
  EXPECT_EQ(ids, (std::vector<int64_t>{30}));
  EXPECT_TRUE(failed_ids.empty());

  // No refresh for longer than control_timeout_s, despite an unexpired spline.
  tick(15.53, 1.0);
  EXPECT_NEAR(commands.back().a, -1.2, 1e-6);
  EXPECT_EQ(state, "BRAKE");
  tick(15.55, 0.004);
  EXPECT_LE(commands.back().a, 0.0);
  EXPECT_GE(0.004 + commands.back().a * 0.01, -1e-8);
  tick(15.56);
  tick(15.57);
  EXPECT_EQ(state, "HOLD");
  tick(15.80, 0, false);
  EXPECT_EQ(state, "UNVERIFIED_STOP");
  tick(15.82, 1.0);
  EXPECT_LT(commands.back().a, 0.0);
  // New path can release. Revoking it must brake on the next control tick.
  submit(line(31, 15.85, 1.5));
  tick(15.85, 1.0);
  EXPECT_GT(commands.back().a, 0.0);
  invalidate(31);
  tick(15.86, 1.0);
  EXPECT_NEAR(commands.back().a, -1.2, 1e-6);
  EXPECT_EQ(state, "BRAKE");
  EXPECT_EQ(ids, (std::vector<int64_t>{30, 31}));
  EXPECT_TRUE(failed_ids.empty());
}

TEST_F(Control, future_sample_cannot_displace_fresh_odometry) {
  tick(16., .6);
  // Delivery over /car_odom may precede the matching /clock callback.
  // Retain the last fresh sample and apply the new one only when due.
  tick(16.01, -.55, true, -.01);
  ASSERT_FALSE(commands.empty());
  EXPECT_NE(state, "UNVERIFIED_STOP");
  EXPECT_LT(commands.back().a, 0.);
  tick(16.03, 0., false);
  EXPECT_GT(commands.back().a, 0.);
  tick(16.15, 0., false);
  EXPECT_EQ(state, "UNVERIFIED_STOP");
}

TEST_F(Control, forward_restart_after_a_negative_stop_residual) {
  tick(17., -.000001);
  ASSERT_FALSE(commands.empty());
  EXPECT_LE(commands.back().a, .000001/.01);
  submit(line(42, 17.02, .4));
  tick(17.02, -.000001, true, .005);
  ASSERT_EQ(state, "TRACK");
  ASSERT_FALSE(commands.empty());
  EXPECT_GT(commands.back().a, .01);
  invalidate(42);
  tick(17.04, -.000001, true, .005);
  EXPECT_LE(commands.back().a, .000001/.01);
}

TEST_F(Control, tracking_reserves_speed_for_outstanding_acceleration) {
  // The simulator integrates /car/cmd, not the separately clamped Twist.
  // A second solve can run before the acceleration is reflected in odometry.
  tick(18., 1.98);
  submit(line(43, 18.02, 2.));
  tick(18.02, 1.98);
  ASSERT_EQ(state, "TRACK");
  ASSERT_FALSE(commands.empty());
  const double accel = commands.back().a;
  ASSERT_GT(accel, 0.);
  tick(18.03, 1.99995, true, .005);
  ASSERT_EQ(state, "TRACK");
  EXPECT_LE(commands.back().a, 0.);
  // A positive correction may resume when headroom genuinely returns.
  tick(18.04, 1.975);
  ASSERT_EQ(state, "TRACK");
  EXPECT_GT(commands.back().a, 0.);
  EXPECT_LE(1.975 + .02 * commands.back().a, 2.);
}
