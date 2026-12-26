#include <gtest/gtest.h>
#include "plan_manage/passage_windows.h"
using namespace tgh;
namespace {
std::vector<Motion> sample(double delay,double speed) {
  return {{{0,0},0,0,0,delay},{{4,0},0,speed,0,2+delay},{{5,0},0,0,0,3+delay}};
}
bool pass(const Motion& a,const Motion& b) {return a.p.x()<4 || a.time>3 || b.time<2;}
}
TEST(Windows, yield_in_place) {
  auto one=windows(false,0,2.,3,.1,3.,sample,pass);
  auto two=windows(true,0,2.,3,.1,3.,sample,pass);
  EXPECT_TRUE(one.empty());
  ASSERT_FALSE(two.empty());
  EXPECT_GT(two.front().front().time,1.);
  EXPECT_EQ(schedule(1,2,3).size(),1u);
  EXPECT_EQ(schedule(2,2,3).size(),3u);
  auto order=schedule(3,2,3);
  ASSERT_EQ(order.size(),6u);
  EXPECT_EQ(order[0].first,0);
  EXPECT_EQ(order[1].first,1);
  EXPECT_EQ(order[2].first,0);
  EXPECT_TRUE(prefer({4,0,1},{6,0,2},0,1.));
}
TEST(Windows, detour) {
  EXPECT_TRUE(windows(true,0,2.,3,.1,3.,sample,[](const auto&,const auto&){return false;}).empty());
  EXPECT_FALSE(windows(true,0,2.,3,.1,3.,sample,[](const auto&,const auto&){return true;}).empty());
  for(auto [branch,j]:schedule(2,2,3)) EXPECT_EQ(branch,0);
  EXPECT_EQ(schedule(3,2,3)[1].first,1);
  auto moving=windows(true,1.,2.,3,.1,3.,sample,pass);
  EXPECT_TRUE(moving.empty());
}
TEST(Windows, margin_order) {
  Rank a{4,.1,1},b{4,.4,2};
  EXPECT_TRUE(prefer(b,a,1,1.));
  EXPECT_FALSE(prefer(a,b,1,1.));
  EXPECT_TRUE(prefer(a,b,1,0.));
  b.margin=.1;
  EXPECT_TRUE(prefer(a,b,0,1.));
  EXPECT_TRUE(prefer(b,a,2,1.));
  EXPECT_NEAR(slack(1.,[](double delay){return delay<.25;}),.25,.002);
}
TEST(Windows, continuous_profile) {
  // Incompatible gate times cannot be combined across speed profiles.
  EXPECT_TRUE(windows(true,0.,2.,3,.1,3.,sample,[](const Motion& a,const Motion& b){
    return a.p.x()==0 ? b.time>3 : a.time<3;
  }).empty());
}

TEST(Windows, stop_extending_wait_at_the_first_unsafe_stationary_interval) {
  int checked=0;
  std::vector<double> departures;
  auto rollout=[&](double delay,double cap) {
    departures.push_back(delay);
    return sample(delay,cap);
  };
  auto paths=windows(true,0.,2.,3,.1,2.,rollout,
                     [](const Motion&,const Motion&){return false;},
                     .6,[&](){return ++checked<3;});
  EXPECT_TRUE(paths.empty());
  EXPECT_EQ(3,checked);
  EXPECT_EQ((std::vector<double>{0.,.1,.2}),departures);
}

TEST(Windows, duplicate_caps_leave_room_for_a_later_window) {
  // The length constraint limits all three requested speeds to the same
  // actual profile, up to bisection roundoff. A second window opens at 1s.
  auto saturate=[](double delay,double cap){return sample(delay,.4+1e-10*cap);};
  auto open=[](const Motion& a,const Motion&){
    return a.p.x()<4 || a.time<2.5 || a.time>=3.;
  };
  auto paths=windows(true,0.,2.,3,.1,2.,saturate,open);
  ASSERT_EQ(2u,paths.size());
  EXPECT_DOUBLE_EQ(0.,paths[0].front().time);
  EXPECT_DOUBLE_EQ(1.,paths[1].front().time);
  paths=windows(true,0.,2.,3,.1,2.,sample,open);
  ASSERT_EQ(3u,paths.size());
  EXPECT_GT(paths[0][1].speed,paths[1][1].speed);
}

TEST(Windows, local_speed_limit_collapses_only_identical_departures) {
  std::vector<std::pair<double,double>> attempts;
  const double local_limit=.6;
  auto rollout=[&](double delay,double cap) {
    attempts.emplace_back(delay,cap);
    return sample(delay,cap);
  };
  // A gate closes at 100 ms and reopens at 200 ms. The same cap
  // at a different start time still needs a new rollout.
  auto gate=[](const Motion& a,const Motion&){return a.time<.05 || a.time>.15;};
  auto paths=windows(true,0.,2.,3,.1,.2,rollout,gate,local_limit);
  ASSERT_EQ(2u,paths.size());
  EXPECT_DOUBLE_EQ(.2,paths.back().front().time);
  ASSERT_EQ(3u,attempts.size());
  for(size_t i=0;i<attempts.size();++i) {
    EXPECT_DOUBLE_EQ(.1*i,attempts[i].first);
    EXPECT_DOUBLE_EQ(local_limit,attempts[i].second);
  }
  attempts.clear();
  paths=windows(true,.8,2.,3,.1,.2,rollout,gate,1.1);
  ASSERT_EQ(2u,paths.size());
  EXPECT_DOUBLE_EQ(1.1,paths[0][1].speed);
  EXPECT_DOUBLE_EQ(.9,paths[1][1].speed);
}

TEST(Windows, sample_nonuniform_spline) {
  Spline s;
  s.knots={-3,-2,-1,0,1,3,5,7,9};
  // Greville abscissae give x(t)=t through the nonuniform knot.
  for(size_t i=0;i<5;++i)
    s.points.emplace_back((s.knots[i+1]+s.knots[i+2]+s.knots[i+3])/3,0.);
  s.yaw={0,.1,.2,.3,.4};
  const auto states=sampleSpline(s,123.,.5,.3);
  ASSERT_GT(states.size(),2u);
  EXPECT_DOUBLE_EQ(123.,states.front().time);
  EXPECT_DOUBLE_EQ(126.,states.back().time);
  double last=122.9;
  for(const auto& a:states) {
    EXPECT_GT(a.time,last);
    EXPECT_LE(a.time-last,.3+1e-10);
    EXPECT_NEAR(a.time-123.,a.p.x(),1e-10);
    EXPECT_NEAR(1.,a.speed,1e-10);
    EXPECT_NEAR(.1+.2*(a.time-123.)/3,a.yaw,1e-10);
    EXPECT_NEAR(0.,a.steering,1e-10);
    last=a.time;
  }
}

TEST(Windows, sample_holds_and_departures) {
  Spline s;
  s.points={{0,0},{0,0},{0,0},{0,0},{0,1},{0,1},{0,1}};
  s.knots={-3,-2,-1,0,1,2,3,4,5,6,7};
  s.yaw.assign(s.points.size(),M_PI_2);
  auto states=sampleSpline(s,8.,.5);
  ASSERT_GT(states.size(),21u);
  for(int i=0;i<=20;++i) {
    EXPECT_NEAR(8.+i*.05,states[i].time,1e-12);
    EXPECT_DOUBLE_EQ(0.,states[i].speed);
    EXPECT_NEAR(M_PI_2,states[i].yaw,1e-12);
    EXPECT_DOUBLE_EQ(0.,states[i].p.y());
  }
  EXPECT_GT(states[21].speed,0.);
  EXPECT_DOUBLE_EQ(0.,states.back().speed);
  EXPECT_DOUBLE_EQ(12.,states.back().time);
  EXPECT_NEAR(1.,states.back().p.y(),1e-12);

  s.points[3].y()=1e-5;
  states=sampleSpline(s,8.,.5);
  ASSERT_GT(states.size(),1u);
  EXPECT_DOUBLE_EQ(0.,states[0].speed);
  EXPECT_GT(states[1].speed,0.);
  EXPECT_TRUE(sampleSpline(s,8.,.5,0.).empty());
  s.knots[4]=s.knots[3];
  EXPECT_TRUE(sampleSpline(s,8.,.5).empty());
  s.knots[4]=1.;
  s.yaw[0]=NAN;
  EXPECT_TRUE(sampleSpline(s,8.,.5).empty());
}

TEST(Windows, active_braking_handover) {
  Profile active={{{0,0},0,.6,.1,1.},{{.054,0},.01,.48,0,1.1},{{.096,0},.015,.36,-.1,1.2}};
  Motion measured=active.front();
  measured.p.x()=.03;
  auto next=forecast(measured,1.15,active,Vehicle{.5,.785,2.,1.5,2.5});
  EXPECT_NEAR(.42,next.speed,1e-8);
  EXPECT_NEAR(.105,next.p.x(),1e-8);
  EXPECT_NEAR(-.05,next.steering,1e-8);
  EXPECT_NEAR(.0125,next.yaw,1e-8);
  // A queued trajectory cannot drive odometry before its start.
  measured.time=.8;
  EXPECT_DOUBLE_EQ(.6,forecast(measured,.9,active,Vehicle{.5,.785,2.,1.5,2.5}).speed);
  measured.time=1.;measured.speed=.05;
  EXPECT_LE(forecast(measured,1.1,active,Vehicle{.5,.785,2.,1.5,2.5}).speed,.201);
}

TEST(Windows, delayed_odometry_crosses_the_start_of_the_active_reference) {
  const Profile active={{{.05,0},0,1.,0,1.},{{.144,0},0,.88,0,1.1}};
  const Motion measured{{0.,0.},0,1.,0,.95};
  // Coast until the handover, then follow the 1.2 m/s^2 braking ramp.
  const auto early=forecast(measured,.98,active,Vehicle{});
  EXPECT_NEAR(.03,early.p.x(),1e-10);
  EXPECT_DOUBLE_EQ(1.,early.speed);
  const auto end=forecast(measured,1.1,active,Vehicle{});
  EXPECT_NEAR(.144,end.p.x(),1e-10);
  EXPECT_NEAR(.88,end.speed,1e-10);

  // With a large tracking error, only the 100 ms after the handover
  // are available to accelerate, in the measured vehicle frame.
  const Motion slow{{1.,2.},M_PI_2,.1,0,.95};
  const auto lag=forecast(slow,1.1,active,Vehicle{});
  EXPECT_NEAR(.25,lag.speed,1e-10);
  EXPECT_NEAR(1.,lag.p.x(),1e-10);
  EXPECT_NEAR(2.+.1*.15+.5*1.5*.1*.1,lag.p.y(),1e-10);
}

TEST(Windows, forecast_cannot_borrow_reference_speed) {
  const Vehicle car{.5,.785,2.,1.5,2.5};
  const Profile active={{{0,0},0,2.,0,1.},{{.24,0},0,2.,0,1.12}};
  const Motion measured{{.1,.2},M_PI/2,.05,0,1.};
  const auto next=forecast(measured,1.12,active,car);
  const double reachable=.05*.12+.5*car.max_acc*.12*.12;
  EXPECT_NEAR(next.speed,.05+car.max_acc*.12,1e-10);
  EXPECT_NEAR(next.p.x(),measured.p.x(),1e-10);
  EXPECT_NEAR(next.p.y(),measured.p.y()+reachable,1e-10);
  // A stopped reference cannot instantaneously stop a moving car either.
  const Profile stopped={{{0,0},0,0,0,1.},{{0,0},0,0,0,1.1}};
  const auto moving=forecast({{0,0},0,1.,0,1.},1.1,stopped,car);
  EXPECT_NEAR(moving.p.x(),.1-.5*car.max_acc*.1*.1,1e-10);
}

TEST(Windows, forecast_turn_limited_by_measured_travel_and_steering) {
  const Vehicle car{.5,.785,2.,1.5,2.5};
  const Profile turn={{{0,0},0,2.,.6,1.},{{.19,.05},.26,2.,.6,1.1}};
  const Motion measured{{0,0},0,.05,0,1.};
  const auto next=forecast(measured,1.1,turn,car);
  const double distance=.05*.1+.5*car.max_acc*.1*.1;
  EXPECT_LE(next.p.norm(),distance+1e-10);
  EXPECT_GT(next.p.y(),0.);
  EXPECT_GT(next.yaw,0.);
  EXPECT_LE(next.yaw,distance*std::tan(.1*car.steering_rate)/car.wheel_base+1e-10);
  EXPECT_LE(next.steering,.1*car.steering_rate+1e-10);
}

TEST(Windows, short_stop_integrates_the_remaining_acceleration) {
  // At a handover after the terminal knot both endpoint speeds can be
  // zero. The accelerating/decelerating interior still travels forward.
  const Profile active={{{0.,0.},0.,.01,0.,0.},{{.00125,0.},0.,.045,0.,.05},
                        {{.004,0.},0.,.06,0.,.1},{{.00675,0.},0.,.045,0.,.15},
                        {{.008,0.},0.,0.,0.,.2}};
  const auto next=forecast({{0.,0.},0.,0.,0.,0.},.25,active,Vehicle{.5,.785,2.,1.5,2.5});
  EXPECT_NEAR(.0075,next.p.x(),1e-8);
  EXPECT_NEAR(0.,next.speed,1e-8);
  EXPECT_DOUBLE_EQ(.25,next.time);
}

TEST(Windows, branch_choice_changes_with_blockage_duration) {
  // A common departure with one short route (3 s nominal, 4 s after
  // yielding) and a disjoint 6 s route. Only the short route crosses.
  for(bool persistent:{false,true})for(int strategy:{1,2,3}) {
    std::vector<Profile> choices[2];
    Rank best{INFINITY,0,0};
    for(auto [branch,k]:schedule(strategy,2,3)) {
      if(!k) {
        auto proposal=[&](double delay,double) {
          return Profile{{{0.,0.},0.,0.,0.,0.},{{2.,branch?2.:0.},0.,1.,0.,delay+2},
                         {{4.,0.},0.,0.,0.,delay+(branch?6.:3.)}};
        };
        choices[branch]=windows(strategy!=1,0.,2.,3,.1,2.,proposal,
          [&](const Motion& a,const Motion&){return branch || a.p.x()!=2 || (!persistent && a.time>=3);});
      }
      if(k>=int(choices[branch].size()))continue;
      Rank candidate{choices[branch][k].back().time,0,branch+1};
      if(prefer(candidate,best,0,1.))best=candidate;
    }
    if(strategy==1 || (strategy==2 && persistent))EXPECT_EQ(0,best.branch);
    else {
      EXPECT_EQ(persistent?2:1,best.branch);
      EXPECT_DOUBLE_EQ(persistent?6.:4.,best.cost);
    }
  }
}
