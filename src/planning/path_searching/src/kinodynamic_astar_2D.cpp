/**
* This file is part of Fast-Planner.
*
* Copyright 2019 Boyu Zhou, Aerial Robotics Group, Hong Kong University of Science and Technology, <uav.ust.hk>
* Developed by Boyu Zhou <bzhouai at connect dot ust dot hk>, <uv dot boyuzhou at gmail dot com>
* for more information see <https://github.com/HKUST-Aerial-Robotics/Fast-Planner>.
* If you use this code, please cite the respective publications as
* listed on the above website.
*
* Fast-Planner is free software: you can redistribute it and/or modify
* it under the terms of the GNU Lesser General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* Fast-Planner is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU Lesser General Public License
* along with Fast-Planner. If not, see <http://www.gnu.org/licenses/>.
*/

#include <path_searching/kinodynamic_astar_2D.h>
#include <path_searching/dubins.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_map>

namespace fast_planner {
namespace {
constexpr double eps = 1e-9;

Eigen::Vector2d heading(double yaw) { return {std::cos(yaw), std::sin(yaw)}; }

// Store priorities by value: reducing an OPEN node's cost must not change
// an existing heap entry in place. Obsolete entries are skipped when popped.
struct Entry {
  double f, g;
  PathNodePtr node;
  bool operator<(const Entry& other) const {
    return f == other.f ? g < other.g : f > other.f;
  }
};

bool positive(double x) { return x > 0. && std::isfinite(x); }
}  // namespace

void KinodynamicAstar2D::setParam(ros::NodeHandle& nh) {
  ros::NodeHandle p(nh, "search_2D");
  max_tau_ = p.param("max_tau", .4);
  init_max_tau_ = p.param("init_max_tau", max_tau_);
  max_vel_ = p.param("max_vel", -1.);
  max_acc_ = p.param("max_acc", -1.);
  w_time_ = p.param("w_time", 10.);
  horizon_ = p.param("B_Spline_LocalPlanner", true) ? p.param("horizon", 7.) : 2.;
  resolution_ = p.param("resolution_astar", .1);
  yaw_resolution_ = p.param("yaw_resolution", 10.) * M_PI / 180.;
  vel_resolution_ = p.param("vel_resolution", .1);
  time_resolution_ = p.param("time_resolution", .8);
  lambda_heu_ = p.param("lambda_heu", 1.);
  allocate_num_ = p.param("allocate_num", 100000);
  check_num_ = p.param("check_num", 5);
  obs_dis_ = p.param("obs_dis", .2);
  steering_radian_ = p.param("steering_angle", 30.) * M_PI / 180.;
  steering_angle_discrete_num_ = p.param("steering_angle_discrete_num", 2);
  acc_discrete_num_ = p.param("acc_discrete_num", p.param("vel_discrete_num", 1));
  wheel_base_ = p.param("wheel_base", .8);
  steering_penalty_ = p.param("steering_penalty", 1.3);
  steering_change_penalty_ = p.param("steering_change_penalty", 1.5);
  reversing_penalty_ = p.param("reversing_penalty", 2.);
  shot_distance_ = p.param("shot_distance", 5.);
  expand_time_ = p.param("expand_time", .1);
  show_search_tree_ = p.param("show_search_tree", true);
  reverse_enable_ = p.param("reverse_enable", false);
}

void KinodynamicAstar2D::init() {
  reset();
  path_node_pool_.clear();
  if (!edt_environment_ || !edt_environment_->sdf_map_ || allocate_num_ <= 0 ||
      check_num_ <= 0 || steering_angle_discrete_num_ <= 0 || acc_discrete_num_ <= 0 ||
      !positive(steering_radian_) || steering_radian_ >= M_PI_2 ||
      !(obs_dis_ >= 0.) || !(shot_distance_ >= 0.) || !(lambda_heu_ >= 0.) ||
      !std::isfinite(shot_distance_ + obs_dis_ + lambda_heu_)) return;
  for (double x : {max_vel_, max_acc_, max_tau_, init_max_tau_, wheel_base_, w_time_,
                   resolution_, vel_resolution_, yaw_resolution_, time_resolution_, horizon_,
                   expand_time_, steering_penalty_, steering_change_penalty_, reversing_penalty_})
    if (!positive(x)) return;
  steering_radius_ = wheel_base_ / std::tan(steering_radian_);
  Eigen::Vector3d size;
  edt_environment_->getMapRegion(origin_, size);
  path_node_pool_.resize(allocate_num_);
}

void KinodynamicAstar2D::reset() {
  trajectory_.clear();
  use_node_num_ = 0;
}

void KinodynamicAstar2D::prepareGuide() {
  topo_path_distance_.clear();
  if (topo_path_.size() < 2) return;
  pcl::PointCloud<pcl::PointXY>::Ptr cloud(new pcl::PointCloud<pcl::PointXY>);
  for (const auto& p : topo_path_) {
    if (!p.allFinite()) return;
    pcl::PointXY point;
    point.x = p.x();
    point.y = p.y();
    cloud->push_back(point);
  }
  guide_tree_.setInputCloud(cloud);
  topo_path_distance_.resize(topo_path_.size(), 0.);
  for (size_t i = topo_path_.size() - 1; i > 0; --i)
    topo_path_distance_[i-1] = topo_path_distance_[i] +
                               (topo_path_[i] - topo_path_[i-1]).head<2>().norm();
}

double KinodynamicAstar2D::estimateHeuristic(const State& state, const State& goal) const {
  double distance = (goal - state).head<2>().norm();
  if (!topo_path_distance_.empty()) {
    pcl::PointXY query;
    query.x = state.x();
    query.y = state.y();
    std::vector<int> index(1);
    std::vector<float> squared(1);
    if (guide_tree_.nearestKSearch(query, 1, index, squared) == 1) {
      // Project onto the adjacent edges to avoid jumps between sparse guide points.
      const size_t nearest = index.front();
      double best = std::numeric_limits<double>::infinity(), remaining = 0.;
      for (size_t i = std::max<size_t>(1, nearest);
           i <= nearest + 1 && i < topo_path_.size(); ++i) {
        const Eigen::Vector2d edge = (topo_path_[i] - topo_path_[i-1]).head<2>();
        const Eigen::Vector2d offset = state.head<2>() - topo_path_[i-1].head<2>();
        const double t = std::clamp(offset.dot(edge) / std::max(eps, edge.squaredNorm()), 0., 1.);
        const double d = (offset - t * edge).norm();
        if (d < best) {
          best = d;
          remaining = topo_path_distance_[i] + (1. - t) * edge.norm();
        }
      }
      distance = std::max(distance, remaining + best);
    }
  }
  // Relax steering and use the minimum time of a speed-limited 1-D motion.
  const double v = std::abs(state(3)), vf = std::abs(goal(3));
  const double peak2 = max_acc_ * distance + .5 * (v*v + vf*vf);
  const double peak = std::min(max_vel_, std::sqrt(peak2));
  const double cruise = std::max(0., peak2 - max_vel_*max_vel_) / (max_acc_ * max_vel_);
  const double time = std::max(std::abs(goal(3) - state(3)) / max_acc_,
                               (2.*peak - v - vf) / max_acc_ + cruise);
  return w_time_ * time;
}

KinodynamicAstar2D::State KinodynamicAstar2D::propagate(const Segment& edge, double t) const {
  State out = edge.start;
  const double s = (out(3) + .5 * edge.acceleration * t) * t;
  const double turn = s * std::tan(edge.steering) / wheel_base_;
  // Exact constant-curvature bicycle integration under constant acceleration.
  const double chord = std::abs(turn) < eps ? s : s * std::sin(.5*turn) / (.5*turn);
  out.head<2>() += chord * heading(out(2) + .5*turn);
  out(2) = std::remainder(out(2) + turn, 2.*M_PI);
  out(3) += edge.acceleration * t;
  if (std::abs(out(3)) < eps) out(3) = 0.;
  return out;
}

bool KinodynamicAstar2D::clear(const State& state, double time) const {
  const Eigen::Vector2d xy = state.head<2>();
  if (!state.allFinite() || !edt_environment_->sdf_map_->isInMap2D(xy)) return false;
  Eigen::Vector3d pos(xy.x(), xy.y(), ground_height_);
  const double distance = edt_environment_->evaluateCoarseEDT(pos, dynamic_ ? time : -1., true);
  return std::isfinite(distance) && distance > 0. && distance >= obs_dis_;
}

// Zero rejects invalid controls before integration or a map lookup.
int KinodynamicAstar2D::sampleCount(const Segment& edge) const {
  const double v0 = edge.start(3), v1 = v0 + edge.acceleration * edge.duration;
  const double speed = std::max(std::abs(v0), std::abs(v1));
  const double normal = speed * speed * std::tan(edge.steering) / wheel_base_;
  const bool reversal = (v0 > eps && v1 < -eps) || (v0 < -eps && v1 > eps);
  // Both speed and normal acceleration attain their maxima at an endpoint.
  // Changing direction requires a node at rest.
  if (!positive(edge.duration) || std::abs(edge.steering) > steering_radian_ + eps ||
      speed > max_vel_ + eps || reversal || (!reverse_enable_ && v1 < -eps) ||
      std::hypot(edge.acceleration, normal) > max_acc_ + eps) return 0;

  const double spacing = .5 * std::min(resolution_, edt_environment_->sdf_map_->getResolution());
  const double count = std::max({double(check_num_), std::ceil(edge.duration / expand_time_),
                                 std::ceil(speed * edge.duration / spacing)});
  if (!positive(count) || count >= std::numeric_limits<int>::max()) return 0;
  return int(count);
}

bool KinodynamicAstar2D::clearSamples(const Segment& edge, double time, int count,
                                     const State& end) const {
  for (int i = 1; i < count; ++i) {
    const double t = edge.duration * i / count;
    if (!clear(propagate(edge, t), time + t)) return false;
  }
  return clear(end, time + edge.duration);
}

bool KinodynamicAstar2D::feasible(const Segment& edge, double time, State* end) const {
  const int count = sampleCount(edge);
  if (!count) return false;
  const State next = propagate(edge, edge.duration);
  if (!clearSamples(edge, time, count, next)) return false;
  if (end) *end = next;
  return true;
}

// A Dubins curve supplies only the geometry of a possible connection. Build a
// feasible speed profile before accepting it, without retiming the search prefix.
bool KinodynamicAstar2D::connect(const PathNode& node, const State& goal, int direction,
                                  std::vector<Segment>& shot) const {
  const auto& start = node.state;
  if (direction * start(3) < 0. || direction * goal(3) < 0.) return false;
  const double offset = direction < 0 ? M_PI : 0.;
  double a[] = {start.x(), start.y(), start(2) + offset};
  double b[] = {goal.x(), goal.y(), goal(2) + offset};
  DubinsPath::DubinsPath curve;
  if (DubinsPath::dubins_init(a, b, steering_radius_, &curve) != EDUBOK) return false;

  struct Arc { double length, curvature; };
  std::vector<Arc> arcs;
  double distance = 0.;
  for (double param : curve.param) {
    const double length = curve.rho * param;
    if (length <= eps) continue;
    double q[3], k;
    if (DubinsPath::dubins_path_sample(&curve, distance + .5*length, q, &k) != EDUBOK)
      return false;
    // The speed passes below can only lower the boundary speed on a turn.
    if (arcs.empty() && k != 0. && std::abs(start(3)) - std::sqrt(max_acc_ / std::abs(k)) > eps)
      return false;
    if (k == 0. && distance == 0. && std::abs(length - DubinsPath::dubins_path_length(&curve)) < eps) {
      // On a straight connection the switching distances are known exactly.
      // Splitting at them avoids braking early due to spatial discretization.
      const double v2 = start(3)*start(3), vf2 = goal(3)*goal(3);
      if (std::abs(v2 - vf2) > 2.*max_acc_*length + eps) return false;
      const double peak2 = std::min(max_vel_*max_vel_, max_acc_*length + .5*(v2 + vf2));
      const double up = (peak2-v2)/(2.*max_acc_), down = (peak2-vf2)/(2.*max_acc_);
      for (double ds : {up, length - up - down, down})
        if (ds > eps) arcs.push_back({ds, 0.});
      break;
    }
    // Include the midpoint even on a very short rest-to-rest connection.
    const double half = std::ceil(.5 * length / resolution_);
    if (!positive(half) || half >= std::numeric_limits<int>::max()/2) return false;
    const int n = 2 * int(half);
    arcs.insert(arcs.end(), n, {length/n, k});
    distance += length;
  }
  if (arcs.empty()) return false;
  const double final_curvature = std::abs(arcs.back().curvature);
  if (final_curvature > 0. && std::abs(goal(3)) - std::sqrt(max_acc_ / final_curvature) > eps)
    return false;

  // u = speed². On an arc of length ds the larger endpoint w must satisfy
  // ((w-u)/(2 ds))² + (curvature * w)² <= max_acc². Solve this quadratic
  // forward for acceleration, then backward for braking into the next arc.
  const auto reachable = [&](double u, const Arc& arc) {
    const double ds2 = 2. * arc.length, k = arc.curvature;
    const double factor = 1. + ds2*ds2*k*k;
    const double radicand = factor*max_acc_*max_acc_ - k*k*u*u;
    return (u + ds2 * std::sqrt(std::max(0., radicand))) / factor;
  };
  std::vector<double> u(arcs.size()+1, max_vel_ * max_vel_);
  u.front() = start(3)*start(3);
  u.back() = goal(3)*goal(3);
  for (size_t i = 0; i < arcs.size(); ++i) {
    const double k = std::abs(arcs[i].curvature);
    if (k > 0.) {
      u[i] = std::min(u[i], max_acc_/k);
      u[i+1] = std::min(u[i+1], max_acc_/k);
    }
    u[i+1] = std::min(u[i+1], reachable(u[i], arcs[i]));
  }
  for (size_t i = arcs.size(); i > 0; --i)
    u[i-1] = std::min(u[i-1], reachable(u[i], arcs[i-1]));
  if (std::abs(std::sqrt(u.front()) - std::abs(start(3))) > eps ||
      std::abs(std::sqrt(u.back()) - std::abs(goal(3))) > eps) return false;

  State state = start;
  double time = node.time;
  shot.clear();
  for (size_t i = 0; i < arcs.size(); ++i) {
    const double speed_sum = std::sqrt(u[i]) + std::sqrt(u[i+1]);
    if (!positive(speed_sum)) return false;
    const double dt = 2. * arcs[i].length / speed_sum;
    const double acceleration = (direction * std::sqrt(u[i+1]) - state(3)) / dt;
    const double steering = std::atan(direction * wheel_base_ * arcs[i].curvature);
    const Segment edge{state, acceleration, steering, dt};
    if (!feasible(edge, time, &state)) return false;
    shot.push_back(edge);
    time += dt;
  }
  return (state - goal).head<2>().norm() < 1e-7 &&
         std::abs(std::remainder(state(2) - goal(2), 2.*M_PI)) < 1e-7 &&
         std::abs(state(3) - goal(3)) < eps && clear(goal, time);
}

int KinodynamicAstar2D::search(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                               Eigen::Vector3d start_acc, double start_yaw,
                               Eigen::Vector3d end_pt, Eigen::Vector3d end_vel, double end_yaw,
                               bool init, bool dynamic, double time_start, bool /*gen_search*/) {
  reset();
  if (path_node_pool_.empty() || !start_pt.allFinite() || !end_pt.allFinite() ||
      !start_vel.allFinite() || !end_vel.allFinite() || !start_acc.allFinite() ||
      !std::isfinite(start_yaw) || !std::isfinite(end_yaw)) return NO_PATH;
  dynamic_ = dynamic;
  if (!dynamic || time_start == -1.) time_start = 0.;
  if (!std::isfinite(time_start) || time_start < 0.) return NO_PATH;
  ground_height_ = start_pt.z();

  // Project measured odometry onto the car's heading. A requested terminal
  // velocity, unlike measured odometry, must already satisfy no side slip.
  const auto forward = heading(start_yaw);
  const double v0 = forward.dot(start_vel.head<2>());
  const double vf = heading(end_yaw).dot(end_vel.head<2>());
  if (start_vel.head<2>().norm() > max_vel_ + eps || std::abs(vf) > max_vel_ + eps ||
      (end_vel.head<2>() - vf * heading(end_yaw)).norm() > 1e-6 ||
      (!reverse_enable_ && (v0 < -eps || vf < -eps))) return NO_PATH;
  State start, goal;
  start << start_pt.x(), start_pt.y(), std::remainder(start_yaw, 2.*M_PI), v0, 0., 0.;
  goal << end_pt.x(), end_pt.y(), std::remainder(end_yaw, 2.*M_PI), vf, 0., 0.;
  if (!clear(start, time_start) || (!dynamic && !clear(goal, time_start))) return NO_PATH;
  // Reject an impossible straight final approach before an initial coasting
  // edge can overshoot the stop and generate a spurious full-circle shot.
  const Eigen::Vector2d displacement = (goal-start).head<2>();
  const double range = displacement.norm();
  if (!reverse_enable_ && range <= shot_distance_ &&
      (displacement - range * forward).norm() < eps &&
      std::abs(std::remainder(end_yaw-start_yaw, 2.*M_PI)) < eps &&
      std::abs(v0*v0 - vf*vf) > 2.*max_acc_*range + eps) return NO_PATH;
  prepareGuide();

  // A different speed at the same pose changes the reachable set. Previous
  // steering is needed only if changing it affects the transition cost.
  using Key = Eigen::Matrix<int, 6, 1>;
  std::unordered_map<Key, PathNodePtr, matrix_hash<Key>> discovered;
  std::priority_queue<Entry> open;
  auto keyFor = [&](const State& x, int steering, double time) {
    Key key;
    const int velocity = x(3) == 0. ? 0 :
        (x(3) < 0. ? -1 : 1) * std::max(1, int(std::round(std::abs(x(3)) / vel_resolution_)));
    double yaw = x(2) + M_PI;
    if (yaw >= 2.*M_PI) yaw -= 2.*M_PI;
    key << std::floor((x.x() - origin_.x()) / resolution_ + eps),
           std::floor((x.y() - origin_.y()) / resolution_ + eps),
           std::floor(yaw / yaw_resolution_), velocity,
           steering_change_penalty_ == 1. ? 0 : steering,
           dynamic ? int(std::floor((time - time_start) / time_resolution_ + eps)) : 0;
    return key;
  };

  auto enqueue = [&](PathNodePtr parent, const Segment& edge, int grade, double cost) {
    const int count = parent ? sampleCount(edge) : 0;
    if (parent && !count) return;
    const State state = parent ? propagate(edge, edge.duration) : start;
    const double time = parent ? parent->time + edge.duration : time_start;
    if (!state.allFinite() || !edt_environment_->sdf_map_->isInMap2D(Eigen::Vector2d(state.head<2>())))
      return;
    Key key = keyFor(state, grade, time);
    // The mandatory initial control can end in the same cell as the start.
    // Only its successor is free to choose a new control.
    if (!parent && init) key(4) = steering_angle_discrete_num_ + 1;
    const auto it = discovered.find(key);
    PathNodePtr n = it == discovered.end() ? nullptr : it->second;
    if (n && (n->node_state == IN_CLOSE_SET || cost >= n->g_score)) return;
    if (!n && use_node_num_ >= allocate_num_) return;
    // Dominated successors need no EDT queries. Keep the previous OPEN entry
    // intact until every sample of the cheaper replacement has passed.
    if (parent && !clearSamples(edge, parent->time, count, state)) return;
    if (!n) {
      n = &path_node_pool_[use_node_num_++];
      discovered.emplace(key, n);
    }
    n->index = key.head<3>();
    n->state = state;
    n->parent = parent;
    n->input << edge.acceleration, edge.steering, 0.;
    n->duration = edge.duration;
    n->time = time;
    n->time_idx = key(5);
    n->steering_grade = grade;
    n->direction = state(3) < 0. ? PathNode::BACKWARD : PathNode::FORWARD;
    n->node_state = IN_OPEN_SET;
    n->mid_states_num_ = 0;
    n->g_score = cost;
    n->f_score = cost + lambda_heu_ * estimateHeuristic(state, goal);
    open.push({n->f_score, cost, n});
  };

  const auto edgeCost = [&](const Segment& edge, int previous_grade, int grade) {
    double cost = edge.duration * (w_time_ + edge.acceleration*edge.acceleration);
    if (grade != 0) cost *= steering_penalty_;
    if (grade != previous_grade) cost *= steering_change_penalty_;
    if (edge.start(3) + .5*edge.acceleration*edge.duration < 0.) cost *= reversing_penalty_;
    return cost;
  };
  double best_cost = std::numeric_limits<double>::infinity();
  enqueue(nullptr, {start, 0., 0., 0.}, 0, 0.);
  std::vector<Segment> shot;
  while (!open.empty()) {
    const auto entry = open.top();
    open.pop();
    PathNodePtr node = entry.node;
    if (node->node_state == IN_CLOSE_SET || entry.g != node->g_score) continue;
    if (entry.f >= best_cost) break;
    node->node_state = IN_CLOSE_SET;
    const State& x = node->state;
    const double v = x(3);
    const double distance = (goal - x).head<2>().norm();
    const bool continued = init && !node->parent &&
        (std::abs(v) > eps || std::abs(forward.dot(start_acc.head<2>())) > eps);
    if (distance <= eps && std::abs(std::remainder(goal(2)-x(2), 2.*M_PI)) <= eps &&
        std::abs(v-vf) <= eps) {
      retrievePath(*node, {});
      return REACH_END;
    }
    if (!continued && distance <= shot_distance_) {
      const bool behind = (goal - x).head<2>().dot(heading(x(2))) < 0.;
      const int first = reverse_enable_ && behind ? -1 : 1;
      // A feasible connector can still be an expensive loop. Treat the
      // complete connection like a goal in OPEN, including its control cost.
      for (int direction : {first, -first}) {
        if (direction < 0 && !reverse_enable_) continue;
        if (!connect(*node, goal, direction, shot)) continue;
        double cost = node->g_score;
        int previous = node->steering_grade;
        for (const auto& edge : shot) {
          const int grade = std::lround(edge.steering * steering_angle_discrete_num_ / steering_radian_);
          cost += edgeCost(edge, previous, grade);
          previous = grade;
        }
        if (cost < best_cost) {
          best_cost = cost;
          retrievePath(*node, shot);
        }
      }
      if (entry.f >= best_cost) break;
    }
    if ((x - start).head<2>().norm() >= horizon_) {
      if (!trajectory_.empty()) break;
      if (range <= horizon_ && (topo_path_distance_.empty() ||
                                topo_path_distance_.front() <= horizon_)) continue;
      retrievePath(*node, {});
      return REACH_HORIZON;
    }

    // A full pool prevents expansion, but a queued state can still reach
    // the horizon or connect to the goal without allocating another node.
    if (use_node_num_ >= allocate_num_) continue;
    const auto expand = [&](double acceleration, double steering, int grade, double dt) {
      const Segment edge{x, acceleration, steering, dt};
      const double cost = edgeCost(edge, node->steering_grade, grade);
      enqueue(node, edge, grade, node->g_score + cost);
    };

    if (continued) {
      const double longitudinal = forward.dot(start_acc.head<2>());
      const double lateral = forward.x()*start_acc.y() - forward.y()*start_acc.x();
      const double steering = std::abs(v) > eps ? std::atan(wheel_base_*lateral/(v*v)) : 0.;
      const int grade = std::lround(steering * steering_angle_discrete_num_ / steering_radian_);
      expand(longitudinal, steering, grade, .5*init_max_tau_);
      continue;
    }

    // Saturate the sampled acceleration at zero or the speed limit by
    // adjusting the control for the whole edge, never by clipping its result.
    for (double dt : {max_tau_, .5*max_tau_}) {
      const double lower = (v > 0. || !reverse_enable_) ? 0. : -max_vel_;
      const double upper = v < 0. ? 0. : max_vel_;
      double last = std::numeric_limits<double>::infinity();
      for (int i = -acc_discrete_num_; i <= acc_discrete_num_; ++i) {
        const double requested = max_acc_ * i / acc_discrete_num_;
        const double acceleration = std::clamp(requested, (lower-v)/dt, (upper-v)/dt);
        if (acceleration == last || (v == 0. && acceleration == 0.)) continue;
        last = acceleration;
        expand(acceleration, 0., 0, dt);
        for (int j = 1; j <= steering_angle_discrete_num_; ++j) {
          const double angle = j * steering_radian_ / steering_angle_discrete_num_;
          expand(acceleration, angle, j, dt);
          expand(acceleration, -angle, -j, dt);
        }
      }
    }
    if (dynamic && v == 0.) expand(0., 0., 0, time_resolution_);
  }
  return trajectory_.empty() ? NO_PATH : REACH_END;
}

void KinodynamicAstar2D::retrievePath(const PathNode& node, const std::vector<Segment>& shot) {
  trajectory_.clear();
  for (const auto* n = &node; n->parent; n = n->parent)
    trajectory_.push_back({n->parent->state, n->input(0), n->input(1), n->duration});
  std::reverse(trajectory_.begin(), trajectory_.end());
  trajectory_.insert(trajectory_.end(), shot.begin(), shot.end());
  if (trajectory_.empty()) trajectory_.push_back({node.state, 0., 0., 0.});
}

std::vector<Eigen::Vector3d> KinodynamicAstar2D::getKinoTraj(double& delta_t) {
  if (trajectory_.empty() || !positive(delta_t)) return {};
  double total = 0.;
  for (const auto& edge : trajectory_) total += edge.duration;
  if (total == 0.) {
    const auto& x = trajectory_.front().start;
    return {{x.x(), x.y(), ground_height_}};
  }
  const double intervals = std::max(1., std::ceil(total / delta_t - eps));
  if (!positive(total) || intervals >= std::numeric_limits<int>::max()) return {};
  delta_t = total / intervals;
  std::vector<Eigen::Vector3d> samples;
  size_t j = 0;
  double begin = 0.;
  for (int i = 0; i <= int(intervals); ++i) {
    const double t = i * delta_t;
    while (j + 1 < trajectory_.size() && t > begin + trajectory_[j].duration)
      begin += trajectory_[j++].duration;
    const Segment& edge = trajectory_[j];
    const State x = propagate(edge, std::clamp(t - begin, 0., edge.duration));
    samples.emplace_back(x.x(), x.y(), ground_height_);
  }
  return samples;
}

void KinodynamicAstar2D::getDerivatives(std::vector<Eigen::Vector3d>& derivatives) {
  derivatives.clear();
  if (trajectory_.empty()) return;
  derivatives.resize(4, Eigen::Vector3d::Zero());
  for (int i : {0, 1}) {
    const Segment& edge = i ? trajectory_.back() : trajectory_.front();
    const State x = i ? propagate(edge, edge.duration) : edge.start;
    const auto tangent = heading(x(2));
    const Eigen::Vector2d normal(-tangent.y(), tangent.x());
    derivatives[i].head<2>() = x(3) * tangent;
    derivatives[i+2].head<2>() = edge.acceleration * tangent +
        x(3)*x(3) * std::tan(edge.steering) / wheel_base_ * normal;
  }
}

void KinodynamicAstar2D::getSamples(double& ts, std::vector<Eigen::Vector3d>& points,
                                    std::vector<Eigen::Vector3d>& derivatives) {
  points = getKinoTraj(ts);
  derivatives.clear();
  if (!points.empty()) getDerivatives(derivatives);
}

std::vector<PathNodePtr> KinodynamicAstar2D::getVisitedNodes() {
  std::vector<PathNodePtr> nodes;
  nodes.reserve(use_node_num_);
  for (int i = 0; i < use_node_num_; ++i) nodes.push_back(&path_node_pool_[i]);
  return nodes;
}

std::vector<Eigen::Vector4d> KinodynamicAstar2D::getSearchTree() {
  std::vector<Eigen::Vector4d> lines;
  if (!show_search_tree_) return lines;
  for (int i = 1; i < use_node_num_; ++i) {
    const auto& n = path_node_pool_[i];
    const Segment edge{n.parent->state, n.input(0), n.input(1), n.duration};
    const int steps = std::max(1, int(std::ceil(edge.duration / expand_time_)));
    State prev = edge.start;
    for (int j = 1; j <= steps; ++j) {
      const State x = propagate(edge, edge.duration * j / steps);
      lines.emplace_back(prev.x(), prev.y(), x.x(), x.y());
      prev = x;
    }
  }
  return lines;
}

}  // namespace fast_planner
