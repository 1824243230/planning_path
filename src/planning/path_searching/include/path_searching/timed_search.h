#pragma once
#include "plan_env/corridor.h"
#include <array>
#include <functional>

namespace tgh {
struct Motion {
  Vec p;
  double yaw=0,speed=0,steering=0,time=0;
};
using StateKey=std::array<long long,6>;
using SweptCheck=std::function<bool(const std::vector<Vec>&,double,double)>;

// Time-indexed research branch of KinodynamicAstar2D. No shared open
// list, static guide cache or length-based resampling across trials.
class TimedSearch {
 public:
  TimedSearch(Vehicle car,double grid,SweptCheck check):car_(car),grid_(grid),check_(std::move(check)){}
  StateKey key(const Motion& s) const;
  bool advance(const Motion& start,double speed,double steering,double dt,Motion& end) const;
  bool connect(const Motion& start,Vec goal,double yaw) const;
  std::vector<Motion> wait(Motion state,double duration) const;
  double entrySpeed(const Motion& start,const std::vector<Vec>& guide) const;
  std::vector<Motion> follow(Motion start,const std::vector<Vec>& guide,double speed,double delay,
                             double horizon,double dt,double brake) const;
 private:
  Vehicle car_;
  double grid_;
  SweptCheck check_;
};
}  // namespace tgh
