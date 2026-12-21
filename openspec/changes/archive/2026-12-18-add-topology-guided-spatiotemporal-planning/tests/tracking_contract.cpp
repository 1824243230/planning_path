#include <gtest/gtest.h>
#include "plan_env/interval_occupancy.h"
#include "plan_env/obstacle_tracker.h"
#include "plan_env/ray_layers.h"

namespace {
using namespace tgh;

Grid openGrid() {
  return {100, 100, .1, Vec(-5, -5), std::vector<char>(10000, 0)};
}

std::vector<Track> approach(Tracker& tracker) {
  std::vector<Track> tracks;
  for (int i = 0; i < 5; ++i)
    tracks = tracker.update(1. + .1 * i, {{{1.05 + .08 * i, .05}, .35}});
  return tracks;
}

TEST(TrackingContract, occlusion_reacquire) {
  Tracker tracker;
  const auto seen = approach(tracker);
  ASSERT_EQ(1u, seen.size());
  ASSERT_TRUE(seen[0].trusted);
  Limits limits;
  limits.horizon = .5;
  for (double stamp : {1.5, 1.6}) {
    const auto hidden = tracker.update(stamp, {});
    ASSERT_EQ(1u, hidden.size());
    EXPECT_EQ(seen[0].id, hidden[0].id);
    EXPECT_DOUBLE_EQ(1.4, hidden[0].stamp);
    EXPECT_FALSE(hidden[0].trusted);
    const auto region = reach(hidden[0], stamp, stamp, C3, limits);
    ASSERT_TRUE(region.valid);
    EXPECT_EQ(C1, region.model);
    const double extent = limits.ep + limits.speed * (stamp - 1.4);
    EXPECT_NEAR(seen[0].p.x() + extent, region.support(Vec::UnitX()), 1e-9);
    EXPECT_NEAR(seen[0].p.x() - extent, -region.support(-Vec::UnitX()), 1e-9);

    // The scan is still fresh at 1.91 s, the target measurement is not.
    const Scene scene{1, stamp, openGrid(), hidden};
    Occupancy field(scene, limits);
    EXPECT_FALSE(field.check({seen[0].p}, stamp, stamp, C3));
    EXPECT_EQ("dynamic", field.reason);
    EXPECT_EQ(C1, field.actual);
    EXPECT_TRUE(field.check({Vec(-1, 0)}, stamp, 1.89, C3));
    EXPECT_FALSE(field.check({Vec(-1, 0)}, stamp, 1.91, C3));
    EXPECT_EQ("uncovered", field.reason);
    EXPECT_EQ(seen[0].id, field.blocker);
  }
  const auto back = tracker.update(1.7, {{{1.61, .05}, .35}});
  ASSERT_EQ(1u, back.size());
  EXPECT_EQ(seen[0].id, back[0].id);
  EXPECT_DOUBLE_EQ(1.7, back[0].stamp);
}

TEST(TrackingContract, tentative_occupied) {
  Tracker tracker;
  RayLayers layer(openGrid(), 2);
  const Vec sensor(.05, .05);
  const auto first = tracker.update(1., {{{2.05, .05}, .35}});
  ASSERT_EQ(1u, first.size());
  ASSERT_TRUE(layer.scan(sensor, {{2.05, .05, .6}}, first, 4.));
  EXPECT_EQ(1, layer.grid().at(70, 50));
  EXPECT_EQ(0, layer.grid().at(70, 48));
  EXPECT_EQ(0, layer.grid().at(70, 52));

  // Both new returns are inside the same association gate.
  const auto split = tracker.update(1.1, {{{2.05, -.15}, .35}, {{2.05, .25}, .35}});
  ASSERT_EQ(2u, split.size());
  for (const auto& track : split) EXPECT_FALSE(track.trusted);
  ASSERT_TRUE(layer.scan(sensor, {{2.05, -.15, .6}, {2.05, .25, .6}}, split, 4.));
  EXPECT_EQ(1, layer.grid().at(70, 48));
  EXPECT_EQ(1, layer.grid().at(70, 52));
  EXPECT_EQ(1, layer.grid().at(70, 50));
}

TEST(TrackingContract, short_stop_remains_occupied) {
  Tracker tracker;
  const auto seen = approach(tracker);
  ASSERT_EQ(1u, seen.size());
  ASSERT_TRUE(seen[0].moving);
  const Vec stop(1.37, .05);
  const auto paused = tracker.update(1.5, {{stop, .35}});
  ASSERT_EQ(1u, paused.size());
  EXPECT_EQ(seen[0].id, paused[0].id);
  const Scene scene{1, 1.5, openGrid(), paused};
  Occupancy field(scene, Limits{});
  EXPECT_TRUE(field.check({stop}, 1.5, 1.6, C0));
  EXPECT_FALSE(field.check({stop}, 1.5, 1.6, C3));
  EXPECT_EQ("dynamic", field.reason);
  EXPECT_EQ(seen[0].id, field.blocker);
}
}  // namespace
