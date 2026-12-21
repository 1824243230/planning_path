#pragma once
#include "plan_env/dynamic_scene.h"
#include <string>

namespace tgh {
enum Model { C0,C1,C2,C3 };
struct Limits {
  double ep=.18, ev=.25, speed=1, accel=1, horizon=6;
  // Known inscribed radius, zero if the obstacle family is unspecified.
  double ego=.31, extra=.10, hidden_speed=1., hidden_radius=.35, timing=.0;
  double hidden_min_radius=0;
};
struct Reach {
  bool valid=false;
  Model model=C0;
  std::string reason;
  Vec p,a,b;
  double rv=0,ra=0;
  double support(const Vec& n) const;
};
Reach reach(const Track& t,double start,double end,Model request,const Limits& bounds);
}  // namespace tgh
