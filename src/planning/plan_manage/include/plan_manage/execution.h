#pragma once
#include "plan_manage/research_planner.h"
#include <algorithm>
#include <optional>
#include <stdexcept>

namespace tgh {
// Select a future start before forecasting. The worker still has its
// original wall-clock budget. The ROS-time handover is a separate limit.
class HandoverTiming {
 public:
  double lead(const Config& c) const {
    return (extended_ ? c.budget*.001 : normal(c)) + guard(c);
  }

  static bool inTime(const Config& c,double now,double start) {
    return now+guard(c)<=start+1e-9;
  }

  void completed(const Config& c,double elapsed_s,bool timeout) {
    // Leave room for a final recheck on the next round. A quick round
    // restores the short lead. Never move an already planned trajectory.
    extended_=timeout || !(elapsed_s>=0) || elapsed_s+c.reserve*.001>normal(c)+1e-9;
  }

 private:
  bool extended_=false;
  static double guard(const Config& c) {return c.bounds.timing+.01;} // One MPC period.
  static double normal(const Config& c) {
    // Half a planning step, with at least one reserve each for solving
    // and checking unless the configured budget itself is shorter.
    return std::min(c.budget*.001,std::max(.5*c.grid,2*c.reserve*.001));
  }
};

// Owned by the single ROS callback thread. The planning worker builds
// its own field. Keep the immutable source alive for Occupancy's reference.
class ExecutionChecks {
 public:
  explicit ExecutionChecks(Limits bounds):bounds_(bounds) {}

  // Each independent check starts with clean diagnostics. Only the
  // spatial index and lazy wall geometry survive between checks.
  Occupancy& begin(const Snapshot& scene) {
    if(!scene)throw std::invalid_argument("missing execution snapshot");
    if(source_!=scene) {
      field_.emplace(*scene,bounds_);
      source_=scene;
    } else {
      field_->resetDiagnostics();
    }
    return *field_;
  }

 private:
  const Limits bounds_;
  Snapshot source_;
  std::optional<Occupancy> field_;
};

struct Execution {
  Spline spline;
  double start;
  int64_t id;
  Profile profile;
  Route observation;

  static Execution fromCandidate(const Candidate& v,double start,int64_t id) {
    // A newer scan can see an approaching object before the tracker
    // confirms motion. Keep this reference's own straight approach.
    const auto& r=v.route;
    return {v.spline,start,id,v.profile,r.user_goal && r.path.size()==2 ? r : Route{}};
  }

  // A clamped step from rest is already committed to stopping within
  // one reaction interval. Schedule its replacement near the start of
  // a sensor update, not just before the next one arrives.
  bool awaitObservation(const Config& c,double scan_age) const {
    const auto& p=spline.points;
    return scan_age>.5*c.grid && p.size()==4 && p[0]==p[1] && p[2]==p[3] &&
           spline.knots.size()==8 && spline.knots[4]-spline.knots[3]<=c.reaction+1e-8;
  }

  // On a consumed scan prefer a new observation to a duplicate solve.
  // Bound the wait if scans are late or the active motion is ending.
  bool canWaitForScan(const Config& c,double now,double stamp,double lead) const {
    return now-stamp<c.grid+Config::monitor_period &&
           end(c.control_timeout)>now+lead+Config::monitor_period;
  }

  // MPC stops at the first stationary span, even if the spline continues.
  double end(double timeout) const {
    const auto& p=spline.points;
    const auto& t=spline.knots;
    double duration=std::min(timeout,t[p.size()]-t[3]);
    for(size_t i=3;i<p.size();++i) {
      if(t[i+1]<=t[i])continue;
      if((p[i-3]-p[i]).squaredNorm()+(p[i-2]-p[i]).squaredNorm()+
         (p[i-1]-p[i]).squaredNorm()<1e-16)
        return start+std::min(duration,t[i]-t[3]);
    }
    return start+duration;
  }
};

// Retire just the elapsed ID. Its braking command is already due and the
// dwell after it covers occupancy only. A future handover remains pending.
inline int64_t advanceExecution(std::optional<Execution>& active,std::optional<Execution>& pending,
                                double now,double timeout,double& brake_by) {
  if(pending && pending->start<=now) {
    active=std::move(pending);
    pending.reset();
    brake_by=0;
  }
  if(!active)return 0;
  const double end=active->end(timeout);
  if(now+1e-9<end)return 0;
  const int64_t id=active->id;
  brake_by=end;
  active.reset();
  return id;
}

template<typename Revoke>
void monitorExecution(const std::optional<Execution>& active,const std::optional<Execution>& pending,
                      Occupancy& field,double now,const Config& c,Revoke revoke) {
  for(const auto* path:{&active,&pending}) if(*path) {
    const auto& run=**path;
    // A new scan can invalidate the fallback while the nominal motion
    // still fits. Recheck it until the pending reference takes control.
    if(observationStop(field,c,run.observation,run.spline,run.start) &&
       verify(run.spline,run.start,field,C3,now,c.hold) &&
       (path!=&pending || handoverReserve(run.profile,c,field)))continue;
    // Capture the first conflict before the callback revokes the slots
    // and checks the independent braking sweep.
    Result r;
    r.reason=field.reason;
    r.recordConflict(field);
    revoke(r);
    return;
  }
}
}  // namespace tgh
