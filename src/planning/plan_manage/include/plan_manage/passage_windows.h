#pragma once
#include "bspline_opt/corridor_optimizer.h"
#include "path_searching/timed_search.h"
#include <limits>

namespace tgh {
using Profile=std::vector<Motion>;
// Project measured pose to a handover using only the already active plan.
Motion forecast(const Motion& measured,double time,const Profile& active,const Vehicle& car);
// Sample the transmitted position and yaw curves at absolute times, including
// each nonzero span boundary. A malformed curve produces no usable profile.
Profile sampleSpline(const Spline& s,double start,double wheel_base,double max_step=.05);
using Propagate=std::function<Profile(double,double)>;
using Passage=std::function<bool(const Motion&,const Motion&)>;
// Before each later departure, extend_wait checks one more grid step at rest.
std::vector<Profile> windows(bool adaptive,double speed,double limit,int count,double grid,double max_delay,
                             const Propagate& propagate,const Passage& pass,
                             double local_limit=std::numeric_limits<double>::infinity(),
                             const std::function<bool()>& extend_wait={});
std::vector<std::pair<int,int>> schedule(int strategy,int routes,int count);
struct Rank { double cost,margin; int branch; };
bool prefer(Rank a,Rank b,int current,double weight);
double slack(double upper,const std::function<bool(double)>& verify);
}  // namespace tgh
