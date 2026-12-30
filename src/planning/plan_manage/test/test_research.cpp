#include <gtest/gtest.h>
#include "plan_manage/research_planner.h"
#include "plan_manage/execution.h"
using namespace tgh;
namespace {
Scene road() {return Scene{5,10,{400,400,.1,Vec(-20,-20),std::vector<char>(160000,0)},{}};}
Job job() {
  Job j;
  j.scene=std::make_shared<const Scene>(road());
  j.start={{0,0},0,0,0,10.2};
  j.routes={{1,{{0,0},{8,0}},8}};
  j.epoch=2;
  j.deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(500);
  return j;
}

Job comparison(double obstacle_y) {
  Job j=job();
  auto scene=road();
  scene.tracks.push_back({7,10,{2.4,obstacle_y},{.05,0},.35,.05,true,true,6});
  j.scene=std::make_shared<const Scene>(scene);
  j.config.car.max_vel=1.;
  j.config.bounds.ep=.05;
  j.config.bounds.ev=.02;
  j.config.bounds.speed=.1;
  j.config.bounds.accel=.01;
  j.config.model=C0;
  j.config.strategy=1;
  j.config.max_routes=2;
  j.routes.clear();
  for (double y : {.8,-.9,-1.25})
    j.routes.push_back({int(j.routes.size()+1),{{0,0},{4,y},{8,0}},2*std::hypot(4.,y)});
  return j;
}

void sameTrajectories(const Result& a,const Result& b) {
  ASSERT_EQ(a.candidates.size(),b.candidates.size());
  for(size_t i=0;i<a.candidates.size();++i) {
    const auto& x=a.candidates[i];
    const auto& y=b.candidates[i];
    EXPECT_EQ(x.route.branch,y.route.branch);
    EXPECT_EQ(x.route.path,y.route.path);
    EXPECT_EQ(x.spline.points,y.spline.points);
    EXPECT_EQ(x.spline.knots,y.spline.knots);
    EXPECT_EQ(x.spline.yaw,y.spline.yaw);
    ASSERT_EQ(x.profile.size(),y.profile.size());
    for(size_t k=0;k<x.profile.size();++k) {
      EXPECT_EQ(x.profile[k].p,y.profile[k].p);
      EXPECT_DOUBLE_EQ(x.profile[k].time,y.profile[k].time);
      EXPECT_DOUBLE_EQ(x.profile[k].speed,y.profile[k].speed);
      EXPECT_DOUBLE_EQ(x.profile[k].yaw,y.profile[k].yaw);
      EXPECT_DOUBLE_EQ(x.profile[k].steering,y.profile[k].steering);
    }
  }
}
}

TEST(Research, approaching_detection_before_motion_confirmation) {
  auto j=job();
  auto scene=road();
  scene.tracks.push_back({7,10,{7.1,0},{-.12,0},.45,.04,false,false,8});
  j.start.speed=1.;
  j.routes={{1,{{0,0},{5.4,0}},8,Vec(8,0)}};
  j.scene=std::make_shared<const Scene>(scene);
  const auto out=plan(j);
  ASSERT_GE(out.winner,0)<<out.reason;
  const auto& v=out.candidates[out.winner];
  EXPECT_NEAR(0.,v.profile.back().p.y(),1e-8);
  EXPECT_GT(v.profile.back().p.x(),1.);
  // The next scan can promote the same detection to a moving track.
  scene.tracks.front().moving=true;
  Occupancy field(scene,j.config.bounds);
  EXPECT_TRUE(verify(v.spline,j.start.time,field,C3,j.start.time,j.config.hold));
}

TEST(Research, oncoming_beyond_observation_prefix_requires_a_turn) {
  auto j=job();
  auto scene=road();
  scene.tracks.push_back({7,10,{7.4,0},{-.35,0},.45,.05,true,true,6});
  j.scene=std::make_shared<const Scene>(scene);
  j.start.speed=1.;
  j.routes={{1,{{0,0},{5.4,0}},8,Vec(8,0)}};
  const auto out=plan(j);
  ASSERT_GE(out.winner,0)<<out.reason;
  const auto& v=out.candidates[out.winner];
  EXPECT_EQ(j.routes.front().path,v.route.path);
  EXPECT_GT(std::abs(v.profile.back().p.y()),.25);
  Occupancy field(scene,j.config.bounds);
  EXPECT_TRUE(verify(v.spline,j.start.time,field,C3,j.start.time,j.config.hold));
}

TEST(Research, a_micro_step_must_also_respect_the_approaching_detection) {
  auto j=job();
  auto scene=road();
  scene.tracks.push_back({7,10,{1.63,0},{-.14,0},.45,.04,false,false,8});
  j.scene=std::make_shared<const Scene>(scene);
  j.routes={{1,{{0,0},{.3,0}},8,Vec(8,0)}};
  EXPECT_LT(plan(j).winner,0);
  j.scene=std::make_shared<const Scene>(road());
  auto result=plan(j);
  ASSERT_GE(result.winner,0);
  EXPECT_FALSE(commit(j,result,scene,j.epoch,10.1,20.));
  EXPECT_EQ(result.reason,"approaching-detection");
  EXPECT_EQ(result.blocker,7);
  EXPECT_EQ(scene.tracks.front().p,result.cell);
}

TEST(Research, approaching_detection_after_publication_revokes_the_observation_prefix) {
  auto j=job();
  j.routes={{1,{{0,0},{.3,0}},8,Vec(8,0)}};
  auto result=plan(j);
  ASSERT_GE(result.winner,0);
  ASSERT_TRUE(commit(j,result,*j.scene,j.epoch,10.04,20.));
  const auto& v=result.candidates.at(result.winner);
  const auto run=Execution::fromCandidate(v,j.start.time,7);
  for(bool queued:{true,false}) {
    SCOPED_TRACE(queued);
    const double now=queued?10.1:10.25;
    auto scene=road();
    ++scene.version;
    scene.stamp=now-.02;
    scene.tracks={{21,scene.stamp,{1.5,0},{-.14,0},.45,.04,false,false,8}};
    std::optional<Execution> active,pending;
    (queued?pending:active)=run;
    Occupancy field(scene,j.config.bounds);
    ASSERT_TRUE(verify(run.spline,run.start,field,C3,now,j.config.hold));
    Result conflict;
    monitorExecution(active,pending,field,now,j.config,[&](Result& r){conflict=r;});
    EXPECT_EQ("approaching-detection",conflict.reason);
    EXPECT_EQ(21,conflict.blocker);
    EXPECT_EQ(scene.tracks.front().p,conflict.cell);

    scene.tracks.front().v.x()=.14;
    Occupancy leaving(scene,j.config.bounds);
    monitorExecution(active,pending,leaving,now,j.config,[](Result&){FAIL()<<"receding";});
  }
}

TEST(Research, leave_stopping_room_before_a_stationary_side_target_can_cross) {
  auto j=job();
  j.start.speed=.9;
  auto scene=road();
  const auto& c=j.config;
  const double margin=1.5-.46-c.bounds.ego-c.bounds.extra-c.bounds.ep;
  for(double side:{-1.,1.}) {
    scene.tracks={{7,10,{2.6,side*1.5},Vec::Zero(),.46,.03,false,false,8}};
    j.scene=std::make_shared<const Scene>(scene);
    const auto r=plan(j);
    ASSERT_GE(r.winner,0)<<r.reason;
    const auto& profile=r.candidates.at(r.winner).seed_profile;
    ASSERT_GT(profile.size(),4u);
    EXPECT_LT(profile[1].speed,j.start.speed);
    // By the fourth step even the fastest initial candidate can slow to
    // a speed whose reaction and braking distance fit the lateral gap.
    for(const auto& candidate:r.candidates) if(candidate.accepted) {
      const auto& p=candidate.seed_profile;
      ASSERT_GT(p.size(),4u);
      const double v=p[4].speed;
      EXPECT_LE(v*(c.grid+c.reaction+c.bounds.timing)+v*v/(2*c.brake),margin+1e-8);
    }
  }
  // A passed object or a distant parallel surface cannot slow the car.
  for(Vec p:{Vec(-.1,1.5),Vec(2.6,4.)}) {
    scene.tracks.front().p=p;
    j.scene=std::make_shared<const Scene>(scene);
    const auto r=plan(j);
    ASSERT_GE(r.winner,0);
    EXPECT_TRUE(std::any_of(r.candidates.begin(),r.candidates.end(),[&](const auto& x){
      return x.accepted && x.seed_profile[1].speed>j.start.speed;
    }));
  }
}

TEST(Research, slow_before_steering_saturates) {
  auto j=job();
  auto scene=road();
  scene.tracks.push_back({7,10,{6.5,0},{-.31,0},.45,.05,true,true,6});
  j.scene=std::make_shared<const Scene>(scene);
  j.start.speed=1.4;
  j.routes={{1,{{0,0},{4.75,0}},6.8,Vec(6.8,0)}};
  const auto out=plan(j);
  ASSERT_GE(out.winner,0)<<out.reason;
  for(const auto& c:out.candidates) {
    ASSERT_GE(c.seed_profile.size(),2u);
    EXPECT_LT(c.seed_profile[1].speed,j.start.speed);
    EXPECT_GT(std::abs(c.seed_profile[1].steering),0.);
  }
}

TEST(Research, prediction_and_A_differ_only_by_risk) {
  auto j=comparison(2.4);
  j.config.variant="prediction";
  const auto prediction=plan(j);
  j.config.variant="A";
  const auto risk=plan(j);
  // Clip before scoring. The third branch would have the lowest risk.
  ASSERT_EQ(2u,prediction.candidates.size());
  ASSERT_EQ(2u,risk.candidates.size());
  sameTrajectories(prediction,risk);
  EXPECT_EQ(0,prediction.winner);
  EXPECT_EQ(1,risk.winner);
  const auto& track=j.scene->tracks.front();
  for(size_t i=0;i<2;++i) {
    const auto& p=prediction.candidates[i];
    const auto& q=risk.candidates[i];
    ASSERT_TRUE(p.accepted && q.accepted);
    EXPECT_EQ(j.routes[i].branch,p.route.branch);
    EXPECT_EQ(0.,p.rank.margin);
    EXPECT_EQ(0.,q.rank.margin);
    EXPECT_DOUBLE_EQ(p.route.length/8,p.rank.cost);
    double integral=0;
    for(size_t k=1;k<p.profile.size();++k) {
      const auto& sample=p.profile[k];
      const Vec center=track.p+(sample.time-track.stamp)*track.v;
      const double gap=(center-sample.p).norm()-track.radius-j.config.bounds.ego;
      integral+=(sample.time-p.profile[k-1].time)*std::exp(-std::max(0.,gap));
    }
    EXPECT_NEAR(p.rank.cost+integral,q.rank.cost,1e-10);
  }
  j.config.max_routes=1;
  for(const char* variant : {"prediction","A"}) {
    j.config.variant=variant;
    const auto clipped=plan(j);
    ASSERT_EQ(1u,clipped.candidates.size());
    EXPECT_EQ(0,clipped.winner);
    EXPECT_EQ(j.routes.front().branch,clipped.candidates.front().route.branch);
  }
}

TEST(Research, preserve_observation_before_a_divider) {
  auto j=job();
  j.start.speed=.9;
  j.routes={{1,{{0,0},{2,0},{4,.5}},4.1}};
  auto scene=road();
  scene.tracks.push_back({7,10,{2,-3.2},{-.02,0},.45,.05,true,true,8});
  auto accelerates=[&](){
    j.scene=std::make_shared<const Scene>(scene);
    const auto out=plan(j);
    EXPECT_GE(out.winner,0)<<out.reason;
    return std::any_of(out.candidates.begin(),out.candidates.end(),[&](const Candidate& v) {
      return v.seed_profile.size()>1 && v.seed_profile[1].speed>j.start.speed;
    });
  };
  EXPECT_TRUE(accelerates());
  // The divider obscures the track from the next bend.
  for(int y=187;y<193;++y)for(int x=218;x<222;++x)scene.grid.cells[400*y+x]=1;
  EXPECT_FALSE(accelerates());
  scene.tracks.front().v={-.35,0};
  EXPECT_FALSE(accelerates());
  scene.tracks.front().moving=false;
  EXPECT_TRUE(accelerates());
}

TEST(Research, static_baselines_share_final_dynamic_gate) {
  auto j=comparison(.8);
  j.config.variant="prediction";
  auto prediction=plan(j);
  j.config.variant="A";
  auto risk=plan(j);
  sameTrajectories(prediction,risk);
  for (auto* result : {&prediction,&risk}) {
    j.config.variant=result==&prediction?"prediction":"A";
    ASSERT_EQ(2u,result->candidates.size());
    EXPECT_EQ(2,result->attempted);
    EXPECT_EQ(0,result->constructed);
    EXPECT_EQ(2,result->precheck);
    EXPECT_EQ(1,result->postcheck);
    EXPECT_EQ("dynamic",result->candidates.front().reason);
    EXPECT_EQ(1,result->winner);
    EXPECT_TRUE(commit(j,*result,*j.scene,j.epoch,10.05,40.));
    auto newer=*j.scene;
    newer.version++;
    newer.tracks.front().p={2.4,-.8};
    EXPECT_FALSE(commit(j,*result,newer,j.epoch,10.05,40.));
    EXPECT_EQ(7,result->blocker);
  }
  // Moving the target changes C3 acceptance, never the static proposal.
  auto safe=comparison(2.4);
  safe.config.variant="A";
  sameTrajectories(risk,plan(safe));
}

TEST(Research, p2_corridors_share_time_candidates) {
  auto j=comparison(2.4);
  j.config.strategy=2;
  const auto c0=plan(j);
  ASSERT_GT(c0.candidates.size(),1u);
  for (auto model : {C1,C2,C3}) {
    j.config.model=model;
    const auto other=plan(j);
    sameTrajectories(c0,other);
    for(const auto& v:other.candidates)EXPECT_EQ(j.routes.front().branch,v.route.branch);
  }
}

TEST(Research, p3_applies_the_configured_branch_limit_before_scheduling) {
  auto j=job();
  j.routes.push_back({2,{{0,0},{4,.8},{8,0}},2*std::hypot(4.,.8)});
  j.config.max_routes=1;
  j.config.max_windows=1;
  const auto result=plan(j);
  ASSERT_GE(result.winner,0)<<result.reason;
  EXPECT_EQ(1,result.attempted+result.unexplored);
  ASSERT_EQ(1u,result.candidates.size());
  EXPECT_EQ(1,result.candidates.front().route.branch);
}

TEST(Research, retain_common_seed_when_only_one_corridor_succeeds) {
  auto j=comparison(2.4);
  j.config.bounds.speed=1.;
  j.config.strategy=2;
  j.config.model=C1;
  const auto rejected=plan(j);
  j.config.model=C3;
  const auto accepted=plan(j);
  ASSERT_EQ(3u,rejected.candidates.size());
  ASSERT_EQ(rejected.candidates.size(),accepted.candidates.size());
  for(size_t i=0;i<rejected.candidates.size();++i) {
    const auto& left=rejected.candidates[i];
    const auto& right=accepted.candidates[i];
    EXPECT_FALSE(left.accepted);
    EXPECT_EQ("dynamic",left.reason);
    EXPECT_TRUE(right.accepted);
    EXPECT_TRUE(left.profile.empty());
    ASSERT_GE(left.seed_profile.size(),2u);
    ASSERT_EQ(left.seed_profile.size(),right.seed_profile.size());
    EXPECT_LT(right.seed_profile.size(),right.profile.size());
    for(size_t k=0;k<left.seed_profile.size();++k) {
      const auto& a=left.seed_profile[k];
      const auto& b=right.seed_profile[k];
      EXPECT_EQ(a.p,b.p);
      EXPECT_DOUBLE_EQ(a.time,b.time);
      EXPECT_DOUBLE_EQ(a.speed,b.speed);
      EXPECT_DOUBLE_EQ(a.yaw,b.yaw);
      EXPECT_DOUBLE_EQ(a.steering,b.steering);
    }
  }
}
TEST(Research, variants) {
  for(int model=0;model<=3;++model) {
    Job j=job();
    j.config.model=Model(model); j.config.strategy=2;
    auto r=plan(j);
    ASSERT_GE(r.winner,0)<<r.reason;
    EXPECT_GE(r.postcheck,1);
    const auto& candidate=r.candidates.at(r.winner);
    EXPECT_GT(candidate.spline.points.back().x(),1.);
    EXPECT_EQ(candidate.spline.yaw.size(),candidate.spline.points.size());
    EXPECT_TRUE(commit(j,r,*j.scene,2,10.05,40.));
    EXPECT_EQ(r.constructed,model==0?0:r.attempted);
  }
}
TEST(Research, late_solution) {
  Job j=job();
  auto r=plan(j);
  ASSERT_GE(r.winner,0)<<r.reason;
  auto newer=road();
  newer.version++;
  newer.stamp=10.02;
  EXPECT_TRUE(commit(j,r,newer,2,10.05,40.));
  EXPECT_FALSE(commit(j,r,newer,3,10.05,40.));
  EXPECT_FALSE(commit(j,r,newer,2,10.21,40.));
  newer.tracks.push_back({42,10.02,{1.2,0},{0,0},.4,.1,true,true,3});
  EXPECT_FALSE(commit(j,r,newer,2,10.05,40.));
  EXPECT_EQ(r.blocker,42);
  EXPECT_EQ(newer.tracks.front().p,r.cell);
}

TEST(Research, commit_requires_the_same_footprint_as_the_planning_job) {
  auto j=job();
  auto r=plan(j);
  ASSERT_GE(r.winner,0);
  EXPECT_DOUBLE_EQ(0.,r.conflict_time);
  auto newer=road();
  ++newer.version;
  // The observed wall is 30 cm from the centre line. A 10 cm footprint
  // would fit, the job's 41 cm envelope cannot.
  newer.grid.cells[203*400+201]=1;
  auto narrow=j.config.bounds;
  narrow.ego=.1;
  narrow.extra=0;
  Occupancy wrong(newer,narrow);
  EXPECT_FALSE(commit(j,r,wrong,j.epoch,10.05,20.));
  EXPECT_FALSE(commit(j,r,newer,j.epoch,10.05,20.));
  EXPECT_EQ("clearance",r.reason);
  EXPECT_NEAR(.3,r.cell.y(),1e-8);
}
TEST(Research, budget_fault) {
  Job j=job();auto r=plan(j);
  ASSERT_GE(r.winner,0)<<r.reason;
  EXPECT_FALSE(commit(j,r,*j.scene,2,10.05,101.));
  EXPECT_TRUE(r.timeout);
  j.deadline=std::chrono::steady_clock::now();
  EXPECT_LT(plan(j).winner,0);
  EXPECT_EQ(stopAction(false,false,true),"FAULT");
}
TEST(Research, revoke_conflict) {
  Job j=job();
  auto r=plan(j);
  ASSERT_GE(r.winner,0);
  auto scene=road();scene.stamp=10.8;
  scene.tracks.push_back({8,10.8,{1,0},{0,1},.3,.05,true,true,4});
  Occupancy o(scene,j.config.bounds);
  EXPECT_FALSE(verify(r.candidates[r.winner].spline,10.2,o,C3,10.85,.3));
  EXPECT_EQ(o.blocker,8);
}
TEST(Research, hold_resume) {
  EXPECT_EQ(stopAction(true,false,false),"BRAKE");
  EXPECT_EQ(stopAction(true,true,false),"HOLD");
  Job j=job();
  EXPECT_GE(plan(j).winner,0);
  j.start.speed=.8;
  auto r=plan(j);
  EXPECT_GE(r.winner,0)<<r.reason;
}

TEST(Research, a_crossing_can_still_open_a_later_departure) {
  auto j=job();
  auto scene=road();
  scene.tracks={{8,10,{.802,-1.4},{0.,1.},.35,.04,true,true,8}};
  j.scene=std::make_shared<const Scene>(scene);
  j.start.time=10.12;
  j.routes={{1,{{0,0},{.5,0}},.5}};
  auto& b=j.config.bounds;
  b.timing=.01;
  b.ep=b.ev=b.accel=.005;
  auto result=plan(j);
  ASSERT_GE(result.winner,0)<<result.reason;
  const auto& v=result.candidates.at(result.winner);
  ASSERT_GE(v.seed_profile.size(),3u);
  EXPECT_DOUBLE_EQ(0.,v.seed_profile[1].speed);
  EXPECT_EQ(j.start.p,v.seed_profile[1].p);
  // The first opening may support just a short prefix. A later one
  // must still be considered, and can take the car all the way through.
  EXPECT_TRUE(std::any_of(result.candidates.begin(),result.candidates.end(),[](const Candidate& c){
    return c.accepted && c.seed_profile[1].speed==0 && std::abs(c.profile.back().p.x()-.5)<1e-7;
  }));
  EXPECT_TRUE(commit(j,result,scene,j.epoch,10.05,20.));
}

TEST(Research, rolling_prefix) {
  // No full-length trajectory fits. A shorter verified braking prefix does.
  auto j=job();
  auto view=road();
  for(int x=0;x<400;x++) for(int y=0;y<400;y++) {
    if(y<160 || y>=240 || x<170 || x>=305) view.grid.cells[400*y+x]=-1;
  }
  view.tracks.push_back({1,10,{3.84,1.45},{0.,.1},.45,.03,true,true,8});
  j.scene=std::make_shared<const Scene>(view);
  auto r=plan(j);
  ASSERT_GE(r.winner,0)<<r.reason;
  const auto& c=r.candidates[r.winner];
  EXPECT_GT(c.profile[1].speed,0.);
  EXPECT_GT(c.spline.points.back().x(),.1);
  EXPECT_TRUE(commit(j,r,view,2,10.1,45.));
}

TEST(Research, current_observation_timing) {
  auto j=job();
  auto r=plan(j);
  ASSERT_GE(r.winner,0);
  auto scene=road();scene.stamp=10.8;
  auto limits=j.config.bounds;limits.timing=.01;
  Occupancy field(scene,limits);
  EXPECT_TRUE(verify(r.candidates[r.winner].spline,10.2,field,C3,10.8,.3));
  EXPECT_FALSE(field.check({Vec::Zero()},10.799,11,C3));
}

TEST(Research, curved_branch) {
  Job j=job();
  j.routes={{2,{{0,0},{4,2.8},{8,0}},9.77}};
  auto r=plan(j);
  ASSERT_GE(r.winner,0)<<r.reason;
  auto& end=r.candidates[r.winner].spline.points.back();
  EXPECT_GT(end.y(),1.7);
}

TEST(Research, measured_turn_handover) {
  auto j=job();
  j.routes={{1,{{0,0},{4,.8},{8,0}},8.2}};
  j.start.speed=.65;
  j.start.steering=.07;
  const auto r=plan(j);
  ASSERT_GE(r.winner,0)<<r.reason;
  const auto& a=r.candidates.at(r.winner).profile.front();
  EXPECT_NEAR(a.p.norm(),0.,1e-8);
  EXPECT_NEAR(a.speed,j.start.speed,1e-6);
  EXPECT_NEAR(a.steering,j.start.steering,1e-5);
  EXPECT_NEAR(a.yaw,j.start.yaw,1e-8);
}

TEST(Research, moving_straight_approach_stops_at_the_goal) {
  for(double yaw:{0.,.7})for(double speed:{.3,.8,1.2,1.8,2.}) {
    SCOPED_TRACE(::testing::Message()<<"yaw="<<yaw<<" speed="<<speed);
    auto j=job();
    const Vec axis(std::cos(yaw),std::sin(yaw));
    j.start.p={-.4,.1};
    j.start.yaw=yaw;
    j.start.speed=speed;
    const Vec goal=j.start.p+2.*axis;
    j.routes={{1,{j.start.p,goal},2.}};
    auto result=plan(j);
    ASSERT_GE(result.winner,0)<<result.reason;
    const auto& v=result.candidates.at(result.winner);
    ASSERT_NEAR((v.seed_profile.back().p-goal).norm(),0.,1e-7);
    ASSERT_GE(v.profile.size(),2u);
    EXPECT_NEAR((v.profile.front().p-j.start.p).norm(),0.,1e-8);
    EXPECT_NEAR(v.profile.front().speed,speed,1e-8);
    EXPECT_NEAR((v.profile.back().p-goal).norm(),0.,1e-7);
    EXPECT_NEAR(v.profile.back().speed,0.,1e-8);
    for(size_t i=1;i<v.profile.size();++i) {
      const auto& a=v.profile[i-1];
      const auto& b=v.profile[i];
      EXPECT_GE((b.p-a.p).dot(axis),-1e-9);
      EXPECT_LE(std::abs(b.speed-a.speed),j.config.car.max_acc*(b.time-a.time)+1e-8);
    }
    EXPECT_TRUE(commit(j,result,*j.scene,j.epoch,10.05,20.));
  }
}

TEST(Research, measured_turn_preserves_first_yaw_increment) {
  // Fixed-time free-space rollouts isolate the handover from time changes.
  for (double sign : {-1.,1.}) {
    auto j=job();
    j.config.strategy=1;
    j.routes={{1,{{0,0},{4,sign*.8},{8,0}},8.2}};
    j.start.speed=.65;
    j.start.steering=sign*.07;
    const auto& c=j.config;
    TimedSearch rollout(c.car,c.grid,[](const auto&,double,double){return true;});
    const auto states=rollout.follow(j.start,j.routes.front().path,c.car.max_vel,
                                     0,4.4,c.grid,c.brake);
    ASSERT_GE(states.size(),3u);
    const auto r=plan(j);
    ASSERT_GE(r.winner,0)<<r.reason;
    const auto& points=r.candidates[r.winner].spline.points;
    ASSERT_GE(points.size(),5u);
    for(size_t i=1; i<=2; ++i) {
      const Vec from=points[i+1]-points[i], to=points[i+2]-points[i+1];
      const double turn=std::atan2(from.x()*to.y()-from.y()*to.x(),from.dot(to));
      EXPECT_NEAR(states[i].yaw-states[i-1].yaw,turn,1e-8);
    }
  }
}

TEST(Research, wrong_way_prefix_cannot_win) {
  Job j=job();
  j.start.yaw=M_PI;
  j.routes={{1,{{0,0},{8,0}},8}};
  EXPECT_LT(plan(j).winner,0);
}

TEST(Research, short_straight_stop_preserves_hold_interval) {
  Job j=job();
  auto s=road();
  // At t=10.70 the uncovered frontier permits 4 cm of motion. At
  // t=10.80 even the origin is outside the guaranteed free region.
  for(int y=0;y<400;y++)for(int x=215;x<400;x++)s.grid.cells[400*y+x]=-1;
  j.scene=std::make_shared<const Scene>(s);
  auto r=plan(j);
  ASSERT_GE(r.winner,0)<<r.reason;
  const auto& c=r.candidates.at(r.winner);
  EXPECT_NEAR(.2,c.profile.back().time-j.start.time,1e-8);
  EXPECT_GT(c.profile.back().p.x(),.005);
  double d=c.profile.back().p.x();
  // The cubic p+d(3u^2-2u^3) has constant third derivative.
  double jerk=144*d*d/std::pow(.2,5);
  EXPECT_NEAR(1.+(.2+(8-d)/2.)/6.+jerk/1000.,c.rank.cost,1e-8);
  EXPECT_NEAR(c.profile.front().speed,0.,1e-8);
  EXPECT_NEAR(c.profile.back().speed,0.,1e-8);
  EXPECT_NEAR((c.spline.points.back()-c.profile.back().p).norm(),0.,1e-8);
  Occupancy field(s,j.config.bounds);
  EXPECT_TRUE(verify(c.spline,j.start.time,field,C3,j.start.time,.3));
  EXPECT_FALSE(verify(c.spline,j.start.time,field,C3,j.start.time,.4));
}

TEST(Research, moving_handover_can_finish_inside_two_step_visibility_window) {
  Job j=job();
  j.start.time=10.095;
  auto s=road();
  for(int y=0;y<400;++y)for(int x=215;x<400;++x)s.grid.cells[400*y+x]=-1;
  j.scene=std::make_shared<const Scene>(s);
  // The frontier permits a 0.2 s motion and 0.3 s dwell. Braking from
  // the entry speed is covered, accelerating another grid step is not.
  for(double v:{.04,.12}) {
    j.start.speed=v;
    auto r=plan(j);
    ASSERT_GE(r.winner,0)<<r.reason<<" at "<<v;
    const auto& c=r.candidates.at(r.winner);
    const auto& p=c.profile;
    ASSERT_GT(p.size(),2u);
    EXPECT_NEAR(p.front().speed,v,1e-8);
    EXPECT_NEAR(p.back().time-j.start.time,.2,1e-8);
    EXPECT_NEAR(p.back().speed,0.,1e-8);
    EXPECT_GT(p.back().p.x(),v*v/(2*j.config.brake)-1e-8);
    for(size_t i=1;i<p.size();++i) {
      EXPECT_GE(p[i].p.x(),p[i-1].p.x());
      EXPECT_LE(std::abs(p[i].speed-p[i-1].speed),
                j.config.brake*(p[i].time-p[i-1].time)+1e-8);
    }
    Occupancy field(s,j.config.bounds);
    EXPECT_TRUE(verify(c.spline,j.start.time,field,C3,j.start.time,j.config.hold));
    EXPECT_FALSE(verify(c.spline,j.start.time,field,C3,j.start.time,j.config.hold+.2));
    EXPECT_TRUE(brakingSweep(j.start,j.start.time,j.config,field));
    // A delayed scan can leave the same map in effect on the next
    // 50 ms monitor tick. At that tick revocation must still be possible.
    const auto next_tick=forecast(p.front(),j.start.time+.05,p,j.config.car);
    EXPECT_TRUE(brakingSweep(next_tick,next_tick.time,j.config,field))<<v;
    EXPECT_TRUE(commit(j,r,s,j.epoch,10.05,15.));
    if(v==.12) {
      // A fresh scan narrows the margin. The nominal trajectory still
      // fits, but the independent brake no longer fits. Do not commit.
      auto next=s;
      ++next.version;
      next.stamp+=.01;
      next.grid.origin.x()-=.04;
      Occupancy updated(next,j.config.bounds);
      EXPECT_TRUE(verify(c.spline,j.start.time,updated,C3,j.start.time,j.config.hold));
      EXPECT_FALSE(brakingSweep(j.start,j.start.time,j.config,updated));
      EXPECT_FALSE(commit(j,r,next,j.epoch,10.05,15.));
      // The same observation can also arrive after publication, while
      // the reference is queued but has not taken control yet.
      std::optional<Execution> pending=Execution::fromCandidate(c,j.start.time,7);
      bool revoked=false;
      monitorExecution({},pending,updated,10.06,j.config,[&](Result&){revoked=true;});
      EXPECT_TRUE(revoked);
    }
    EXPECT_FALSE(commit(j,r,s,j.epoch,j.start.time,15.));
  }
  j.start.speed=.22;  // Motion fits, but the independent braking reserve would not.
  EXPECT_LT(plan(j).winner,0);
  j.start.speed=.28;  // A stop would require more than two grid steps.
  EXPECT_LT(plan(j).winner,0);
  j.start.speed=.05;
  j.start.steering=.25;  // Never straighten a turning handover discontinuously.
  EXPECT_LT(plan(j).winner,0);
}

TEST(Research, short_handover_is_independent_of_world_axis_alignment) {
  auto j=job();
  auto s=road();
  for(int y=0;y<400;++y)for(int x=257;x<400;++x)s.grid.cells[400*y+x]=-1;
  j.scene=std::make_shared<const Scene>(s);
  for(double yaw:{.00136,-.015,.034}) {
    const Vec a(4.2,.006),dir(std::cos(yaw),std::sin(yaw));
    const Vec b=a+.008*dir;
    const Spline pulse{{a,a,b,b},{0,0,0,0,.2,.2,.2,.2},{yaw,yaw,yaw,yaw}};
    const auto samples=sampleSpline(pulse,10.,j.config.car.wheel_base);
    ASSERT_GE(samples.size(),3u);
    j.start=forecast(samples.front(),10.08,samples,j.config.car);
    j.routes={{1,{j.start.p,j.start.p+5*dir},5}};
    ASSERT_GT(j.start.speed,.02);
    const auto r=plan(j);
    ASSERT_GE(r.winner,0)<<r.reason<<" steering "<<j.start.steering;
    const auto& path=r.candidates.at(r.winner).profile;
    EXPECT_NEAR(path.front().speed,j.start.speed,1e-8);
    EXPECT_NEAR(path.back().speed,0.,1e-8);
    EXPECT_NEAR(path.back().time,10.28,1e-8);
  }
}

TEST(Research, allow_one_monitor_tick_before_braking_against_a_closing_track) {
  auto j=job();
  j.start.time=10.14;
  j.start.speed=.82;
  auto s=road();
  s.tracks={{5,10,{2.86,0},{-.72,0},.44,.04,true,false,10}};
  j.scene=std::make_shared<const Scene>(s);
  // The nominal first step can be braked, but another control update
  // before revocation would put the stopping point in the reach set.
  Motion first{{.076,0},0,.70,0,10.24};
  Occupancy field(s,j.config.bounds);
  ASSERT_TRUE(brakingSweep(first,first.time,j.config,field));
  ASSERT_FALSE(brakingSweep(first,first.time,j.config,field,.06));
  EXPECT_LT(plan(j).winner,0);
  s.tracks.front().p.x()+=1.;
  j.scene=std::make_shared<const Scene>(s);
  const auto open=plan(j);
  ASSERT_GE(open.winner,0)<<open.reason;
  const auto& p=open.candidates.at(open.winner).profile;
  const auto tick=forecast(p.front(),first.time,p,j.config.car);
  Occupancy room(s,j.config.bounds);
  EXPECT_TRUE(brakingSweep(tick,tick.time,j.config,room,.06));
}

TEST(Research, positive_progress_while_rejoining) {
  Job j=job();
  j.start.yaw=1.16;
  auto scene=road();
  for(int y=215;y<400;y++)for(int x=0;x<400;x++)scene.grid.cells[400*y+x]=-1;
  j.scene=std::make_shared<const Scene>(scene);
  auto r=plan(j);
  ASSERT_GE(r.winner,0);
  EXPECT_GT(r.candidates[r.winner].profile.back().p.x(),0.);
}

TEST(Research, braking_tail_is_time_indexed) {
  auto s=road();
  Config c;
  Motion car{{0.,0.},0.,1.2,0.,10.};
  // The pedestrian can reach the old position after the car has
  // stopped ahead. A single space-time box incorrectly blocks the stop.
  s.tracks.push_back({8,10,{-2.,0},{1.,0},.35,.05,true,false,5});
  Occupancy field(s,c.bounds);
  EXPECT_TRUE(brakingSweep(car,10.,c,field));
  s.tracks.front().p={2.,0};
  Occupancy conflict(s,c.bounds);
  EXPECT_FALSE(brakingSweep(car,10.,c,conflict));
  EXPECT_EQ(8,conflict.blocker);
}

TEST(Research, one_grid_rest_to_rest) {
  Job j=job();
  j.start.time=10.12;
  auto s=road();
  for(int y=0;y<400;y++)for(int x=213;x<400;x++)s.grid.cells[400*y+x]=-1;
  j.scene=std::make_shared<const Scene>(s);
  auto r=plan(j);
  ASSERT_GE(r.winner,0);
  const auto& c=r.candidates.at(r.winner);
  EXPECT_NEAR(.1,c.profile.back().time-j.start.time,1e-8);
  EXPECT_NEAR(.002,c.profile.back().p.x(),1e-8);
  EXPECT_NEAR(0.,c.profile.back().speed,1e-8);
  Occupancy field(s,j.config.bounds);
  EXPECT_TRUE(verify(c.spline,j.start.time,field,C3,j.start.time,.3));
  EXPECT_FALSE(verify(c.spline,j.start.time,field,C3,j.start.time,.4));
}

TEST(Research, compare_verified_prefixes_to_a_common_goal) {
  auto j=job();
  j.config.bounds.horizon=1.4;
  j.config.max_windows=1;
  j.config.margin_weight=0;
  j.routes.push_back({2,{{0,0},{2,0},{2,1},{6,1},{6,0},{8,0}},10});
  const auto result=plan(j);
  ASSERT_EQ(2u,result.candidates.size());
  const auto& a=result.candidates[0];
  const auto& b=result.candidates[1];
  ASSERT_TRUE(a.accepted && b.accepted);
  EXPECT_EQ(a.spline.points,b.spline.points);
  // Both paths start with exactly the same verified stop. A shortcut
  // through the unverified divider would erase the extra 2 m of travel.
  EXPECT_NEAR(2./8.+2./(6*j.config.car.max_vel),b.rank.cost-a.rank.cost,1e-8);
  EXPECT_EQ(result.winner,0);
}

TEST(Research, cannot_coast_until_next_guard_without_braking_room) {
  auto scene=road();
  Config cfg;
  // One guard period at positive acceleration loses the stopping
  // reserve. Braking now is still verifiable in this same observation.
  for(int y=0;y<400;++y)for(int x=220;x<400;++x)scene.grid.cells[400*y+x]=-1;
  Motion car{{0.,0.},0.,.46,0.,10.};
  Occupancy field(scene,cfg.bounds);
  ASSERT_TRUE(brakingSweep(car,10.,cfg,field));
  EXPECT_FALSE(brakingSweep(car,10.,cfg,field,.06));
  EXPECT_EQ("unknown",field.reason);
}

TEST(Research, braking_guard_accounts_for_cruise_after_reaching_speed_limit) {
  auto scene=road();
  Config cfg;
  for(int y=0;y<400;++y)scene.grid.cells[400*y+227]=1; // wall at x=2.7
  Occupancy field(scene,cfg.bounds);
  // A 40 ms old measurement and 60 ms guard give 50 ms at maximum
  // acceleration and 50 ms cruising. The front of the stopping envelope
  // reaches x=2.70079. A single 100 ms linear ramp ends at x=2.69892.
  Motion car{{.006,0.},0.,1.925,0.,9.96};
  ASSERT_TRUE(brakingSweep(car,10.,cfg,field));
  EXPECT_FALSE(brakingSweep(car,10.,cfg,field,.06));
  EXPECT_EQ("clearance",field.reason);
  car.p.x()-=.01;
  EXPECT_TRUE(brakingSweep(car,10.,cfg,field,.06));
  car.speed=1.985; // Reaches the speed limit before the current time.
  EXPECT_TRUE(brakingSweep(car,10.,cfg,field,.06));
}
