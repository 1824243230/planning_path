#pragma once
#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

namespace tgh {
using Vec = Eigen::Vector2d;

struct Grid {
  int nx = 0, ny = 0;
  double resolution = 0;
  Vec origin = Vec::Zero();
  std::vector<char> cells;  // -1 unknown, 0 observed free, 1 occupied; no ego inflation.
  // Current free ray samples, followed by measured occupied endpoints.
  // Only a complete scan can supersede the visibility of old free cells.
  std::vector<Vec> beam_samples;
  bool current_scan=false;
  int at(int x, int y) const {
    if (x < 0 || x >= nx || y < 0 || y >= ny) return -1;
    return static_cast<signed char>(cells[size_t(y)*nx+x]);
  }
  Vec center(int x, int y) const { return origin + resolution * Vec(x+.5, y+.5); }
};

struct Track {
  int id = 0;
  double stamp = 0;
  Vec p = Vec::Zero(), v = Vec::Zero();
  double radius = 0, sigma = 0;
  bool moving = false, trusted = false;
  int hits = 0;
};

struct Scene {
  uint64_t version;
  double stamp;
  Grid grid;
  std::vector<Track> tracks;
};
using Snapshot = std::shared_ptr<const Scene>;

// Owned only by the callback thread. Workers receive immutable copies.
class SceneStore {
 public:
  bool accept(double stamp, double now);
  void publish(double stamp, Grid grid, std::vector<Track> tracks);
  Snapshot get(double now, double max_age);
  void reset() { current_.reset(); last_clock_ = 0; }
  uint64_t generation() const { return version_; }
 private:
  Snapshot current_;
  double last_clock_ = 0;
  uint64_t version_ = 0;
};
}  // namespace tgh
