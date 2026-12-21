#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

#include <bspline/non_uniform_bspline.h>
#include <plan_manage/Bspline.h>

namespace fast_planner {

struct TimedTrajectory {
  int64_t id;
  ros::Time start;
  double duration;
  std::vector<NonUniformBspline> curves;  // Position, velocity, acceleration, yaw, yaw rate.

  double elapsed(ros::Time now) const { return (now - start).toSec(); }
};

// Each consumer owns a queue on its single-threaded callback queue. Never use a
// lookahead-adjusted timestamp here. IDs are monotone for the entire ROS session.
class TrajectoryHandover {
 public:
  bool accept(const plan_manage::Bspline& msg, ros::Time now) {
    current(now);
    const size_t count = msg.pos_pts.size();
    const auto& knots = msg.knots;
    if (msg.traj_id <= highest_ || msg.start_time.isZero() || msg.order != 3 ||
        count < 4 || knots.size() != count + 4 || msg.yaw_pts.size() < 4 ||
        !std::isfinite(msg.yaw_dt) || msg.yaw_dt <= 0) return false;

    if (!std::is_sorted(knots.begin(), knots.end()) || knots[4] <= knots[3]) return false;
    for (size_t i = 0; i < knots.size(); ++i) {
      if (!std::isfinite(knots[i])) return false;
      // Denominators of the first and second derivative control polygons.
      if (i + 1 < count && knots[i + 4] <= knots[i + 1]) return false;
      if (i + 2 < count && knots[i + 4] <= knots[i + 2]) return false;
    }
    const double duration = knots[count] - knots[3];
    const double yaw_duration = (msg.yaw_pts.size() - 3) * msg.yaw_dt;
    if (!std::isfinite(duration) || duration <= 0 || std::abs(yaw_duration - duration) > 1e-6 ||
        now.toSec() >= msg.start_time.toSec() + duration) return false;

    Eigen::MatrixXd positions(count, 3);
    for (size_t i = 0; i < count; ++i) {
      const auto& p = msg.pos_pts[i];
      positions.row(i) << p.x, p.y, p.z;
    }
    Eigen::Map<const Eigen::VectorXd> yaw(msg.yaw_pts.data(), msg.yaw_pts.size());
    if (!positions.allFinite() || !yaw.allFinite()) return false;

    NonUniformBspline pos_curve(positions, 3, knots[4] - knots[3]);
    pos_curve.setKnot(Eigen::Map<const Eigen::VectorXd>(knots.data(), knots.size()));
    auto velocity = pos_curve.getDerivative();
    NonUniformBspline yaw_curve(yaw, 3, msg.yaw_dt);
    TimedTrajectory next{msg.traj_id, msg.start_time, duration,
                         {pos_curve, velocity, velocity.getDerivative(), yaw_curve, yaw_curve.getDerivative()}};
    for (auto& curve : next.curves)
      if (!curve.getControlPoint().allFinite()) return false;
    highest_ = msg.traj_id;
    pending_ = std::move(next);
    return true;
  }

  TimedTrajectory* current(ros::Time now) {
    if (now < last_time_) reset();
    last_time_ = now;
    if (pending_ && now >= pending_->start) {
      active_ = std::move(pending_);
      pending_.reset();
    }
    if (active_ && active_->elapsed(now) >= active_->duration) active_.reset();
    return active_ ? &*active_ : nullptr;
  }

  void invalidate(int64_t through) {
    highest_ = std::max(highest_, through);
    if (active_ && active_->id <= through) active_.reset();
    if (pending_ && pending_->id <= through) pending_.reset();
  }

  void reset() { invalidate(highest_); }

 private:
  int64_t highest_{0};
  ros::Time last_time_;
  std::optional<TimedTrajectory> active_, pending_;
};

}  // namespace fast_planner
