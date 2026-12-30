#include <gtest/gtest.h>
#include "path_searching/timed_search.h"
using namespace tgh;

TEST(Search, invalid_initial_steering_or_time_cannot_start_an_arc) {
  Vehicle car;
  TimedSearch search(car,.1,[](const auto&,double,double){return true;});
  Motion start{{0,0},0.,1.,car.steering+.01,1.},end;
  EXPECT_FALSE(search.advance(start,1.,car.steering,.1,end));
  start.steering=0.;
  start.time=NAN;
  EXPECT_FALSE(search.advance(start,1.,0.,.1,end));
}

TEST(Search, timed_search) {
  Vehicle car{.7,35.5*M_PI/180,2,1.5,2.5};
  EXPECT_NEAR(car.radius(),.7/std::tan(35.5*M_PI/180),1e-10);
  Motion a{{-1,0},0,1,0,1.5},z;
  auto blocked=[](const std::vector<Vec>& q,double t,double u) {
    return u<2 || t>3 || q.back().x()<-.1 || q.front().x()>.1;
  };
  TimedSearch search(car,.1,blocked);
  EXPECT_FALSE(search.advance(a,1,0,1,z));
  EXPECT_FALSE(search.connect(a,Vec(1,0),0));
  EXPECT_FALSE(search.wait(a,2).size());
  Motion late=a; late.time+=2;
  EXPECT_NE(search.key(late),search.key(a));
  EXPECT_TRUE(search.advance(late,1,0,1,z));
  EXPECT_TRUE(search.connect(late,Vec(1,0),0));
  EXPECT_FALSE(search.advance(a,1.9,0,.1,z));
  EXPECT_FALSE(search.advance(a,1,.55,.1,z));
  a.speed=0;
  auto hold=search.wait(a,2.);
  ASSERT_EQ(hold.size(),21u);
  for(int i=0;i<=20;++i) {
    EXPECT_NEAR(hold[i].time,1.5+.1*i,1e-9);
    EXPECT_EQ(hold[i].p,a.p);
  }
}
TEST(Search, stop_tail) {
  Vehicle car;
  TimedSearch search(car,.1,[](const auto&,double,double){return true;});
  Motion start{{0,0},0,0,0,1};
  auto path=search.follow(start,{{0,0},{8,0}},2,.0,4.,.2,1.2);
  ASSERT_GT(path.size(),8u);
  EXPECT_NEAR(path.back().speed,0.,1e-9);
  EXPECT_GT(path.back().p.x(),2.);
  for(size_t i=1;i<path.size();++i) {
    EXPECT_NEAR(path[i].time-path[i-1].time,.2,1e-9);
    EXPECT_LE(std::abs(path[i].speed-path[i-1].speed),car.max_acc*.2+1e-6);
    EXPECT_LE(std::abs(path[i].steering-path[i-1].steering),car.steering_rate*.2+1e-6);
  }
  start.speed=1;
  EXPECT_TRUE(search.follow(start,{{0,0},{8,0}},2,2.,5.,.2,1.2).empty());
}

TEST(Search, near_goal_brakes_without_stretching_to_horizon) {
  TimedSearch search(Vehicle{},.1,[](const auto&,double,double){return true;});
  Motion start{Vec::Zero(),0.,.3,0.,2.};
  auto path=search.follow(start,{{0,0},{.5,0}},2,0,4.4,.1,1.2);
  ASSERT_FALSE(path.empty());
  EXPECT_NEAR(.5,path.back().p.x(),1e-7);
  EXPECT_NEAR(0.,path.back().speed,1e-8);
  EXPECT_LE(path.back().time-start.time,1.21);
  start.speed=0.;
  auto delayed=search.follow(start,{{0,0},{.5,0}},2,.3,4.4,.1,1.2);
  ASSERT_GT(delayed.size(),4u);
  EXPECT_DOUBLE_EQ(0.,delayed[3].speed);
  EXPECT_NEAR(.5,delayed.back().p.x(),1e-7);
}

TEST(Search, shortened_rollout_keeps_the_wait_and_checks_every_step) {
  const Motion start{{0,0},0,0,0,1};
  constexpr double dt=.125, length=27./128.;
  int checks=0;
  TimedSearch search(Vehicle{},dt,[&](const auto&,double begin,double end) {
    EXPECT_DOUBLE_EQ(start.time+checks*dt,begin);
    EXPECT_DOUBLE_EQ(begin+dt,end);
    ++checks;
    return true;
  });
  // After three holds, eight steps with a 5/16 m/s cap reach the goal.
  const auto path=search.follow(start,{{0,0},{length,0}},1,3*dt,4.,dt,1.);
  const std::vector<double> speeds{0,0,0,0,.125,.25,.3125,.3125,.3125,.25,.125,0};
  ASSERT_EQ(speeds.size(),path.size());
  EXPECT_EQ(int(path.size())-1,checks);
  for(size_t i=0;i<path.size();++i)EXPECT_DOUBLE_EQ(speeds[i],path[i].speed);
  EXPECT_DOUBLE_EQ(length,path.back().p.x());
}

TEST(Search, identical_controls_share_one_sweep_only_within_the_same_step) {
  // All three controls collapse to zero at rest. A later hold at the
  // same point still needs its own time-dependent collision check.
  const Motion start{{0,0},0,0,0,1};
  std::vector<double> checks;
  TimedSearch search(Vehicle{},.1,[&](const auto& q,double begin,double) {
    checks.push_back(begin);
    EXPECT_EQ(q.front(),start.p);
    EXPECT_EQ(q.back(),start.p);
    return begin<1.05;
  });
  EXPECT_TRUE(search.follow(start,{{0,0},{8,2}},2,.3,4.4,.1,1.2).empty());
  ASSERT_EQ(2u,checks.size());
  EXPECT_DOUBLE_EQ(1.,checks[0]);
  EXPECT_DOUBLE_EQ(1.1,checks[1]);
}

TEST(Search, distinct_arcs_in_one_state_bin_are_checked_separately) {
  // At low speed the allowed steering increment is smaller than a
  // steering bin. Only the straight alternative clears the first step.
  const Motion start{{0,0},0,.12,0,1};
  int first_checks=0;
  TimedSearch search(Vehicle{},.1,[&](const auto& q,double begin,double) {
    if(begin!=start.time)return true;
    ++first_checks;
    return q.back().y()==0.;
  });
  const auto path=search.follow(start,{{0,0},{8,2}},2,0,4.4,.1,1.2);
  ASSERT_EQ(45u,path.size());
  EXPECT_EQ(2,first_checks);
  EXPECT_DOUBLE_EQ(0.,path[1].steering);
  EXPECT_GT(path.back().p.y(),.5);
  EXPECT_NEAR(0.,path.back().speed,1e-9);
  // The winning path can change parents as the beam is pruned. Replay
  // every retained control from the preceding state to check the chain.
  TimedSearch replay(Vehicle{},.1,[](const auto&,double,double){return true;});
  for(size_t i=1;i<path.size();++i) {
    Motion next;
    ASSERT_TRUE(replay.advance(path[i-1],path[i].speed,path[i].steering,.1,next));
    EXPECT_EQ(path[i].p,next.p);
    EXPECT_DOUBLE_EQ(path[i].yaw,next.yaw);
    EXPECT_DOUBLE_EQ(path[i].time,next.time);
  }
}
