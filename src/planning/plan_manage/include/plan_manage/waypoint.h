#pragma once

#include <nav_msgs/Path.h>
#include <cmath>

namespace tgh {
inline bool hasValidWaypoint(const nav_msgs::Path& path) {
  if (path.poses.empty()) return false;
  const auto& p = path.poses.front().pose.position;
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) && p.z >= -.1;
}
}  // namespace tgh
