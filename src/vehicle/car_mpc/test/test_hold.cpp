#include "control_fixture.h"

TEST_F(Control, stationary_hold) {
  tick(14.00);
  auto wait = line(20, 14.02, 0.0);
  // The first half second is stationary. A positive lookahead into the
  // subsequent moving span must not cause anticipatory acceleration.
  for (size_t i = 4; i < wait.pos_pts.size(); ++i)
    wait.pos_pts[i].x = 0.3 * (i - 3);
  submit(wait);
  for (double t : {14.02, 14.04, 14.06, 14.30, 14.49, 14.51}) {
    tick(t);
    ASSERT_FALSE(commands.empty());
    EXPECT_TRUE(std::isfinite(commands.back().delta));
    EXPECT_DOUBLE_EQ(commands.back().a, 0.0);
    EXPECT_TRUE(ids.empty());
  }
  invalidate(20);
  tick(14.8);
  EXPECT_DOUBLE_EQ(commands.back().a, 0.0);
  submit(line(21, 14.9));
  tick(14.91);
  EXPECT_GT(commands.back().a, 0.0);
  EXPECT_EQ(ids, (std::vector<int64_t>{21}));
}

TEST_F(Control, delayed_hold_does_not_creep) {
  // Hold3 and blind4 produced 1–4.5 mm/s with 5 ms old odometry. Simulate
  // the bicycle's two integration steps between successive command ticks,
  // including a half-period lag before a new command is applied.
  double time = 14.92;
  for (double sign : {1., -1.}) {
    tick(time += .02);
    tick(time += .02);
    double measured = sign * .0045, command = 0.;
    for (int i = 0; i < 32; ++i) {
      tick(time += .01, measured, true, .005);
      ASSERT_FALSE(commands.empty());
      const double next = commands.back().a;
      EXPECT_LE(next * sign, 0.);
      measured += .005 * command;
      EXPECT_GE(measured * sign, -1e-10);
      measured += .005 * next;
      EXPECT_GE(measured * sign, -1e-10);
      command = next;
    }
    EXPECT_EQ(state, "HOLD");
    // Even 60 s of coasting at this residual speed must stay below 1 mm.
    EXPECT_LT(std::abs(measured) * 60., .001);
  }
}
