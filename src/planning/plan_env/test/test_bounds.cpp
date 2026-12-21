#include <gtest/gtest.h>
#include "plan_env/reachable_set.h"
using namespace tgh;
namespace {
Track moving() {return Track{6,10,Vec::Zero(),Vec(1,0),.35,.05,true,true,5};}
}
TEST(Prediction, bounds_at_observation) {
  Limits b;
  b.ep=.1;b.ev=.2;b.speed=1.2;b.accel=.4;
  for(auto [model,l,h]:std::vector<std::tuple<Model,double,double>>{
      {C1,-1.3,1.3},{C2,.5,1.5},{C3,.5,1.3}}) {
    auto r=reach(moving(),11,11,model,b);
    ASSERT_TRUE(r.valid);
    EXPECT_EQ(r.model,model);
    EXPECT_NEAR(-r.support(-Vec::UnitX()),l,1e-9);
    EXPECT_NEAR(r.support(Vec::UnitX()),h,1e-9);
  }
}
TEST(Prediction, inconsistent_bounds) {
  Limits b;
  auto t=moving();
  b.accel=NAN;
  auto fallback=reach(t,10,11,C3,b);
  EXPECT_EQ(fallback.model,C1);
  EXPECT_TRUE(fallback.valid);
  EXPECT_FALSE(fallback.reason.empty());
  b.speed=NAN;
  EXPECT_FALSE(reach(t,10,11,C3,b).valid);
  b.speed=1;b.accel=2;b.ev=.1;b.ep=.01;
  t.v.x()=2;
  // Consistent at both ends, inconsistent at an interior extremum.
  EXPECT_EQ(reach(t,10,11,C3,b).model,C1);
  t.v.x()=.5;
  t.trusted=false;
  EXPECT_EQ(reach(t,10,11,C2,b).model,C1);
}
TEST(Prediction, outside_horizon) {
  Limits b;b.horizon=2;
  EXPECT_TRUE(reach(moving(),10,12,C1,b).valid);
  EXPECT_FALSE(reach(moving(),10,12.01,C3,b).valid);
  EXPECT_FALSE(reach(moving(),9.99,11,C1,b).valid);
  EXPECT_FALSE(reach(moving(),10,9,C2,b).valid);
}
TEST(Prediction, sweep_contains_motion) {
  Limits b;
  b.ep=.1;b.ev=.2;b.accel=.4;b.speed=1.2;
  auto t=moving();
  auto r=reach(t,10.2,11,C3,b);
  ASSERT_TRUE(r.valid);
  for(int i=2;i<=10;++i) for(int angle=0;angle<36;++angle){
    double dt=i*.1,theta=angle*M_PI/18;
    Vec p=t.p+dt*t.v+Vec(cos(theta),sin(theta))*(b.ep+b.ev*dt+.5*b.accel*dt*dt);
    if((p-t.p).norm()>b.ep+b.speed*dt)continue;
    EXPECT_LE(p.dot(Vec::UnitY()),r.support(Vec::UnitY())+1e-9);
    EXPECT_LE(p.dot(Vec::UnitX()),r.support(Vec::UnitX())+1e-9);
  }
}
