#include "plan_env/dynamic_scene.h"
namespace tgh {
bool SceneStore::accept(double stamp, double now) {
  if (now < last_clock_) reset();
  last_clock_ = now;
  return std::isfinite(now) && stamp > 0 && stamp <= now &&
         (!current_ || stamp > current_->stamp);
}

void SceneStore::publish(double stamp, Grid grid, std::vector<Track> tracks) {
  if (!accept(stamp, last_clock_) || grid.nx <= 0 || grid.ny <= 0 ||
      !(grid.resolution > 0) || !std::isfinite(grid.resolution) ||
      !grid.origin.allFinite() || grid.cells.size() != size_t(grid.nx)*grid.ny) return;
  current_ = std::make_shared<const Scene>(Scene{++version_, stamp, std::move(grid), std::move(tracks)});
}

Snapshot SceneStore::get(double now, double max_age) {
  if (!std::isfinite(now) || now < last_clock_) reset();
  last_clock_ = now;
  if (!current_ || !(now-current_->stamp <= max_age)) return {};
  return current_;
}
}  // namespace tgh
