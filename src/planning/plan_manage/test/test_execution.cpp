#include <gtest/gtest.h>
#include "plan_manage/execution.h"
#include "plan_manage/research_planner.h"

namespace tgh {
namespace {
TEST(Execution, reuse_geometry_only_for_the_same_snapshot_and_recheck_time) {
  const auto first=std::make_shared<const Scene>(Scene{
    1,10.,{100,100,.1,{-5,-5},std::vector<char>(10000,0)},
    {{4,10.,{1.5,0},{0.,0.},.35,.05,true,false,5}}});
  ExecutionChecks checks(Limits{});
  auto& early=checks.begin(first);
  EXPECT_TRUE(early.remaining({Vec::Zero()},10.,10.1,C3));
  EXPECT_EQ("untrusted-motion",early.degraded);
  auto& late=checks.begin(first);
  EXPECT_TRUE(late.degraded.empty());
  EXPECT_FALSE(late.remaining({Vec::Zero()},10.6,10.7,C3));
  EXPECT_EQ(4,late.blocker);
  auto& next=checks.begin(first);
  EXPECT_EQ(-1,next.blocker);
  EXPECT_TRUE(next.reason.empty());
  EXPECT_TRUE(next.fallback.empty());
  EXPECT_EQ(Vec::Zero(),next.conflict_cell);
  // A replay can supply a different object with identical timestamps
  // and version. Newly observed walls must replace the old free space.
  auto wall=*first;
  wall.tracks.clear();
  wall.grid.cells[50*100+50]=1;
  auto& blocked=checks.begin(std::make_shared<const Scene>(std::move(wall)));
  EXPECT_FALSE(blocked.remaining({Vec::Zero()},10.,10.1,C3));
  EXPECT_EQ("clearance",blocked.reason);
  EXPECT_TRUE(checks.begin(first).remaining({Vec::Zero()},10.,10.1,C3));
}

Execution move(int id,double start,double dt) {
  return {{{{0,0},{0,0},{.002,0},{.002,0}},{0,0,0,0,dt,dt,dt,dt},{}},start,id,{}};
}
TEST(Execution, handover_targets_half_a_grid_and_recovers_after_a_slow_round) {
  Config c;
  c.bounds.timing=.01;
  HandoverTiming timing;
  EXPECT_NEAR(.070,timing.lead(c),1e-9);
  EXPECT_TRUE(timing.inTime(c,4.05,4.07));
  EXPECT_FALSE(timing.inTime(c,4.051,4.07));
  timing.completed(c,.051,true);
  EXPECT_NEAR(.120,timing.lead(c),1e-9);
  // A slow but successful solve still needs the longer window.
  timing.completed(c,.040,false);
  EXPECT_NEAR(.120,timing.lead(c),1e-9);
  // Even in a very quick frame, retain the normal lead for the next
  // observation and the braking check near an unknown boundary.
  for(double dt:{.030,.010,.001,0.}) {
    timing.completed(c,dt,false);
    EXPECT_NEAR(.070,timing.lead(c),1e-9);
  }
  c.budget=35;
  EXPECT_NEAR(.055,timing.lead(c),1e-9);
  c.budget=100;
  c.reserve=45;
  EXPECT_NEAR(.110,timing.lead(c),1e-9);
  c.bounds.timing=.021;
  EXPECT_NEAR(.121,timing.lead(c),1e-9);
}

TEST(Execution, skip_duplicate_input_only_while_a_replacement_can_still_arrive) {
  Config c;
  c.bounds.timing=.01;
  auto run=move(1,4.,.5);
  EXPECT_TRUE(run.canWaitForScan(c,4.01,3.93,.07));
  EXPECT_FALSE(run.canWaitForScan(c,4.10,3.93,.07)); // late scan
  EXPECT_FALSE(run.canWaitForScan(c,4.39,4.31,.07)); // nearing expiry
  EXPECT_FALSE(move(2,4.,.1).canWaitForScan(c,4.01,3.93,.07));
}
TEST(Execution, revoke_conflict) {
  std::optional<Execution> active=move(8,.95,.5),pending;
  const Scene clear{1,.95,{100,100,.1,{-5,-5},std::vector<char>(10000,0)},{}};
  Occupancy before(clear,{});
  int64_t revoked=0;
  Result conflict;
  auto revoke=[&](Result& r) {
    revoked=active->id;
    active.reset();
    conflict=r;
  };
  monitorExecution(active,pending,before,.95,Config{},revoke);
  ASSERT_TRUE(active);
  EXPECT_EQ(0,revoked);

  // At 1.05 the crossing target is 1.19 m away. C3 covers a combined
  // radius of .94 m plus 1 m/s, entering the third 100 ms interval.
  const Scene crossing{2,1.05,clear.grid,{{7,1.05,{.001,1.19},{0,-1},.35,.05,true,true,6}}};
  Occupancy after(crossing,{});
  monitorExecution(active,pending,after,1.05,Config{},revoke);
  EXPECT_EQ(8,revoked);
  EXPECT_FALSE(active);
  EXPECT_EQ("dynamic",conflict.reason);
  EXPECT_EQ(7,conflict.blocker);
  EXPECT_NEAR(1.25,conflict.conflict_time,1e-9);
}
TEST(Execution, hold_coverage_does_not_extend_motion) {
  std::optional<Execution> active=move(71,12.616,.1),pending;
  double brake_by=0;
  EXPECT_EQ(0,advanceExecution(active,pending,12.715,.5,brake_by));
  EXPECT_EQ(71,advanceExecution(active,pending,12.716,.5,brake_by));
  EXPECT_FALSE(active);
  EXPECT_NEAR(12.716,brake_by,1e-9);
  EXPECT_EQ(0,advanceExecution(active,pending,12.757,.5,brake_by));
  EXPECT_NEAR(12.716,brake_by,1e-9);
}
TEST(Execution, future_handover_survives_timeout) {
  std::optional<Execution> active=move(1,4.,1.),pending=move(2,4.55,.2);
  double brake_by=0;
  EXPECT_EQ(1,advanceExecution(active,pending,4.51,.5,brake_by));
  EXPECT_FALSE(active);
  ASSERT_TRUE(pending);
  EXPECT_DOUBLE_EQ(4.5,brake_by);
  EXPECT_EQ(0,advanceExecution(active,pending,4.55,.5,brake_by));
  ASSERT_TRUE(active);
  EXPECT_EQ(2,active->id);
  EXPECT_FALSE(pending);
  EXPECT_DOUBLE_EQ(0.,brake_by);
}

TEST(Execution, replan_short_stops_on_a_fresh_scan) {
  const Config c;
  auto short_stop=move(1,4.,.2);
  EXPECT_FALSE(short_stop.awaitObservation(c,.02));
  EXPECT_TRUE(short_stop.awaitObservation(c,.08));
  EXPECT_DOUBLE_EQ(4.2,short_stop.end(c.control_timeout));
  EXPECT_FALSE(move(2,4.,.5).awaitObservation(c,.08));
  // A decelerating segment with nonzero entry speed is not a
  // rest-to-rest observation step, even at the same duration.
  short_stop.spline.points[1].x()=.001;
  EXPECT_FALSE(short_stop.awaitObservation(c,.08));
}
TEST(Execution, stop_at_first_stationary_span) {
  std::optional<Execution> active=move(9,3.,.1),pending;
  active->spline.points={{0,0},{1,0},{1,0},{1,0},{1,0},{2,0}};
  active->spline.knots={-.3,-.2,-.1,0,.1,.2,.3,.4,.5,.6};
  double brake_by=0;
  EXPECT_EQ(9,advanceExecution(active,pending,3.1,.5,brake_by));
  EXPECT_FALSE(active);
}
}
}  // namespace tgh
