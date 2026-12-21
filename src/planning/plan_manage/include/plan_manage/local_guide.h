#pragma once
#include <plan_env/reachable_set.h>

namespace tgh {
// Bias the local rollout inside an observed opening. Preserve the EGVG
// vertices and leave execution-time occupancy to the trajectory verifier.
std::vector<Vec> localGuide(const Scene& scene, const std::vector<Vec>& path,
                            double clearance);
std::vector<Vec> rolloutGuide(const Scene& scene,const std::vector<Vec>& path,double clearance);
// A direct observation prefix can end before the oncoming track. Consult
// the navigation goal for conflict detection, keeping the prefix endpoints.
std::vector<Vec> oncomingGuide(const Scene& scene,const std::vector<Vec>& path,Vec goal,
                               const Limits& bounds,double lookahead);
bool losingSightAtBend(const Scene& scene,const std::vector<Vec>& path,
                       const Limits& bounds,double distance,double reaction);
}  // namespace tgh
