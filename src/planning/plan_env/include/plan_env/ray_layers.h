#pragma once
#include "plan_env/dynamic_scene.h"
#include <unordered_map>

namespace tgh {
// A research scan has one source of free-space evidence. Ray hits at all
// heights project into the same columns before any free cell can be written.
class RayLayers {
 public:
  RayLayers(Grid grid, int threshold) : grid_(std::move(grid)), misses_(grid_.cells.size()), threshold_(threshold) {}
  static bool floorReturn(double z, double sensor_z) {
    return std::abs(z)<=.05 && sensor_z>.25 && sensor_z<=1.8;
  }
  bool scan(Vec sensor, const std::vector<Eigen::Vector3d>& points,
            const std::vector<Track>& tracks, double range, double sensor_z=0.);
  const Grid& grid() const { return grid_; }
  bool visibleFree(Vec p) const;
  // Reuse the topology map's cell buffer without cloning the scan samples.
  void inflateCells(double radius, std::vector<char>& cells) const;
  Grid inflated(double radius) const;
 private:
  void expandObstacles(double radius, std::vector<char>& cells) const;
  Grid grid_;
  std::vector<unsigned char> misses_;
  int threshold_;
  std::vector<unsigned char> evidence_;
  struct Hit {Vec point,view;};
  std::unordered_map<size_t,Hit> endpoints_;
};
}  // namespace tgh
