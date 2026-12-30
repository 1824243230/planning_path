#pragma once
#include "plan_env/corridor.h"
#include "plan_env/reachable_set.h"

namespace tgh {
// Thread-local query over an immutable scene. Times are absolute ROS seconds.
class Occupancy {
 public:
  Occupancy(const Scene& s, Limits b);
  // Clear the accumulated degradation as well as the last interval.
  void resetDiagnostics();
  bool check(const std::vector<Vec>& seed,double begin,double end,Model model,Cell* cell=nullptr);
  bool remaining(const std::vector<Vec>& seed,double begin,double end,Model model);
  double conflict_time=0;
  Vec conflict_cell=Vec::Zero();
  std::string degraded;
  const Scene& scene;
  const Limits bounds;
  int blocker=-1;
  std::string reason, fallback;
  Model actual=C0;
 private:
  bool checkInterval(const std::vector<Vec>& seed,double begin,double end,Model model,
                     Cell* cell,bool executing);
  struct Wall {
    Vec point;
    double radius;
  };
  struct Run {
    Vec a,z;
    bool unknown,frontier;
    double approach;
    size_t wall_begin=0,wall_end=0;
    size_t turns=SIZE_MAX;
  };
  struct Turn {
    double origin,radius,penalty;
  };
  struct Range {
    size_t begin=SIZE_MAX,end=0;
  };
  double detour(Run& run,int axis,double travel);
  // Integral image of tiles containing walls or unknown cells. A zero
  // rectangle lets the narrow phase skip every static run in that area.
  bool hasRuns(double left,double right,int first,int last) const;
  int stride_=0;
  std::vector<int> tiles_;
  std::vector<Wall> walls_;
  std::vector<Range> directions_;
  std::vector<Turn> turns_;
  std::vector<std::vector<Run>> rows_;
};
}  // namespace tgh
