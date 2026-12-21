#pragma once
#include <functional>
#include "plan_env/dynamic_scene.h"

namespace tgh {
struct Detection {
  Vec p;
  double radius;
  Vec tangent=Vec::Zero();
  Vec half_size=Vec::Zero();
};

struct TrackingConfig {
  double voxel = .06, link = .24, max_radius = .7, min_radius = .35;
  double gate = .35, max_speed = 1., acceleration = 1., motion_threshold = .18;
  double lost_after = 1., height_min = .25, height_max = 1.8;
  int confirmation = 3;
};

class Tracker {
 public:
  explicit Tracker(TrackingConfig config = {}) : cfg_(config) {}
  std::vector<Detection> cluster(const std::vector<Eigen::Vector3d>& world, Vec sensor) const;
  std::vector<Track> update(double stamp, const std::vector<Detection>& detections);
  void observeFree(const std::function<bool(Vec)>& visible);
  void clear() { state_.clear(); last_ = 0; }
 private:
  struct Filter {
    Track track;
    int clear_frames = 0;
    int return_frames = 0;
    Vec return_position = Vec::Zero();
    int quiet = 0;
    Vec last_detection = Vec::Zero();
    Vec last_size = Vec::Zero();
    Vec last_step = Vec::Zero();
    int motion_steps = 0;
    Eigen::Matrix2d covariance = (Vec(.0025, 4.)).asDiagonal();
  };
  TrackingConfig cfg_;
  int next_id_ = 1;
  double last_ = 0;
  std::vector<Filter> state_;
};
}  // namespace tgh
