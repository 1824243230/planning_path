#pragma once
#include <plan_env/dynamic_scene.h>
#include <optional>

namespace tgh {
struct Route {
  int branch = 0;
  std::vector<Vec> path;
  double length = 0;
  std::optional<Vec> user_goal = std::nullopt;  // Set only for observation prefixes.
  int turn = 0;  // Side of a forward turning arc, +1 left or -1 right.
};

// Replace a direct rearward guide only if an observed turning arc can
// reconnect to the same branch. The rollout still verifies its own sweep.
void guideTurn(const Scene& scene, Route& route, double yaw, double min_radius,
               double clearance, int previous_side);

// The caller owns the goal version. A previous route is only a scoring and
// identity hint for the same goal, never a source of new candidates.
// Pass user_goal when goal is an intermediate observation point.
std::vector<Route> routes(const Scene& scene, Vec start, double yaw, Vec goal,
                          const std::vector<std::vector<Eigen::Vector3d>>& raw,
                          const Route* previous, int limit,
                          std::optional<Vec> user_goal = std::nullopt);

// A visible stopping viewpoint for a blocked global ray. It still needs
// an EGVG connection, a dynamically valid prefix and a fresh handover.
std::optional<Vec> observationGoal(const Scene& scene,Vec start,Vec goal,double reserve);

// Request EGVG legs through observed openings when the primary search has
// found too few branches. A gate by itself does not certify a path.
std::vector<Vec> alternateGates(const Scene& scene, Vec start, Vec goal);
}  // namespace tgh
