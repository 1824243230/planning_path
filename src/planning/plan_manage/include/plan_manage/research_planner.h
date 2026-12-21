#pragma once
#include "bspline_opt/corridor_optimizer.h"
#include "plan_env/interval_occupancy.h"
#include "plan_manage/passage_windows.h"
#include "plan_manage/route_candidates.h"

namespace tgh {
struct Config {
  static constexpr double monitor_period=.05;
  Vehicle car;
  Limits bounds;
  Model model=C3;
  int strategy=3,max_routes=3,max_windows=3;
  std::string variant="standard";
  bool retime=true,read_only=false;
  double control_timeout=.5;
  double budget=100,reserve=20,margin_weight=1,grid=.1,brake=1.2,hold=.3,reaction=.2,age=.35,odom_age=.1;
};
struct Job {
  Config config;
  Snapshot scene;
  Motion start;
  std::vector<Route> routes;
  uint64_t epoch=0;
  int previous=0;
  Deadline deadline;
};
struct Candidate {
  Route route;
  Spline spline;
  Profile seed_profile;  // Timed rollout shared across corridor models.
  Profile profile;
  Rank rank{};
  double tail_length=0;  // Estimated, outside the verified execution prefix.
  bool accepted=false,yield=false;
  std::string reason;
};
struct Result {
  std::vector<Candidate> candidates;
  int winner=-1,attempted=0,constructed=0,precheck=0,postcheck=0,unexplored=0;
  int blocker=-1;
  double conflict_time=0;
  Vec cell=Vec::Zero();
  bool timeout=false;
  bool committed=false;
  std::string reason, fallback;

  void recordConflict(const Occupancy& field) {
    blocker=field.blocker;
    conflict_time=field.reason.empty()?0.:field.conflict_time;
    cell=field.conflict_cell;
  }
};
bool brakingSweep(Motion state,double now,const Config& config,Occupancy& field,double guard=0);
bool handoverReserve(const Profile& profile,const Config& config,Occupancy& field);
bool observationStop(Occupancy& field,const Config& config,const Route& route,
                     const Spline& spline,double begin,double delay=0.);
Result plan(const Job& job);
bool commit(const Job& job,Result& out,const Scene& latest,uint64_t epoch,double now,double elapsed_ms);
bool commit(const Job& job,Result& out,Occupancy& latest,uint64_t epoch,double now,double elapsed_ms);
bool verify(const Spline& s,double start,Occupancy& field,Model model,double now,double hold,double delay=0);
std::string stopAction(bool covered,bool stopped,bool fault);
}  // namespace tgh
