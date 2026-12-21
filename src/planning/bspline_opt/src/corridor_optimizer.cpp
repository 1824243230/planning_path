#include <bspline_opt/corridor_optimizer.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <nlopt.hpp>

namespace tgh {
namespace {
constexpr double kMargin = 1e-6;
constexpr double kTolerance = 1e-9;

// If the current witness violates the next half-plane, a nonempty intersection
// must meet that plane's boundary. Clip the boundary line by all earlier planes.
bool hasIntersection(const std::vector<Plane>& planes, Vec witness) {
  for (size_t i = 0; i < planes.size(); ++i) {
    const auto& p = planes[i];
    if (p.n.dot(witness) <= p.b + kTolerance) continue;
    const Vec origin = p.b * p.n;
    const Vec tangent(-p.n.y(), p.n.x());
    double upper = std::numeric_limits<double>::infinity();
    double lower = -upper;
    for (size_t j = 0; j < i; ++j) {
      const double slope = planes[j].n.dot(tangent);
      const double room = planes[j].b - planes[j].n.dot(origin);
      if (std::abs(slope) < 1e-12) {
        if (room < -kTolerance) return false;
      } else if (slope > 0) {
        upper = std::min(upper, room / slope);
      } else {
        lower = std::max(lower, room / slope);
      }
    }
    if (lower > upper) return false;
    witness = origin + std::clamp(tangent.dot(witness), lower, upper) * tangent;
    if (!witness.allFinite()) return false;
  }
  return true;
}
}  // namespace

Support assemble(const Spline& seed, const std::vector<Cell>& cells) {
  Support result;
  const auto n = seed.points.size();
  const auto& t = seed.knots;
  if (n < 4 || t.size() != n + 4 || t[3] != 0 || t[n] <= 0 ||
      !std::is_sorted(t.begin(), t.end()) ||
      !std::all_of(t.begin(), t.end(), [](double x) { return std::isfinite(x); })) {
    result.reason = "knots";
    return result;
  }

  result.limits.resize(n);
  result.fixed.resize(n);
  for (size_t i = 0; i < n; ++i) {
    if (!seed.points[i].allFinite()) {
      result.reason = "nonfinite_point";
      return result;
    }
    result.fixed[i] = i < 3 || i + 3 >= n;
  }
  for (size_t k = 3; k < n; ++k) {
    if (t[k] == t[k + 1]) continue;
    if (result.spans.size() >= cells.size()) {
      result.reason = "missing_cell";
      return result;
    }
    const auto& cell = cells[result.spans.size()];
    result.spans.push_back({t[k], t[k + 1], {k-3, k-2, k-1, k}});
    const auto& indices = result.spans.back().support;
    const bool holding = std::all_of(indices.begin(), indices.end(),
        [&](size_t i) { return seed.points[i] == seed.points[k]; });
    for (const auto& plane : cell.planes) {
      const double norm = plane.n.norm();
      if (!std::isfinite(norm) || norm <= 1e-12 || !std::isfinite(plane.b / norm)) {
        result.reason = "invalid_plane";
        return result;
      }
      const Plane limit{plane.n / norm, plane.b / norm - kMargin};
      for (size_t i : indices) result.limits[i].push_back(limit);
    }
    if (holding) for (size_t i : indices) result.fixed[i] = true;
  }
  if (result.spans.size() != cells.size()) {
    result.reason = "extra_cell";
    return result;
  }
  for (size_t i = 0; i < n; ++i) {
    if (!result.fixed[i]) {
      if (!hasIntersection(result.limits[i], seed.points[i])) {
        result.reason = "empty_intersection";
        return result;
      }
      continue;
    }
    for (const auto& p : result.limits[i]) {
      if (p.n.dot(seed.points[i]) > p.b + kTolerance) {
        result.reason = "fixed_point";
        return result;
      }
    }
  }
  result.ok = true;
  return result;
}

namespace {
using Clock = std::chrono::steady_clock;

double objective(unsigned, const double* x, double* grad, void* data) {
  const auto& target = *static_cast<const Vec*>(data);
  const Vec d = Eigen::Map<const Vec>(x) - target;
  if (grad) {
    grad[0] = 2 * d.x();
    grad[1] = 2 * d.y();
  }
  return d.squaredNorm();
}

double halfspace(unsigned, const double* x, double* grad, void* data) {
  const auto& p = *static_cast<const Plane*>(data);
  if (grad) {
    grad[0] = p.n.x();
    grad[1] = p.n.y();
  }
  return p.n.dot(Eigen::Map<const Vec>(x)) - p.b;
}
}  // namespace

// Squared deviation from the input and all fixed-knot corridor constraints
// separate by control point. Solve each affected pair of coordinates in 2D,
// with the full intersection of its supports and a single shared time budget.
SplineResult solveSpatial(const Spline& seed, const Support& support, Deadline deadline) {
  if (!support.ok || support.limits.size() != seed.points.size() ||
      support.fixed.size() != seed.points.size()) return {false, {}, "invalid_support"};
  Spline out = seed;
  deadline = std::min(deadline, Clock::now() + std::chrono::milliseconds(15));
  try {
    for (size_t i = 0; i < out.points.size(); ++i) {
      if (Clock::now() >= deadline) return {false, {}, "solver_timeout"};
      Vec& point = out.points[i];
      auto feasible = [&] {
        if (!point.allFinite()) return false;
        for (const auto& p : support.limits[i])
          if (!(p.n.dot(point) <= p.b + kTolerance)) return false;
        return true;
      };
      // Zero residual is the exact global minimum for a feasible seed.
      if (feasible()) continue;
      if (support.fixed[i]) return {false, {}, "fixed_point"};
      auto constraints = support.limits[i];
      nlopt::opt solver(nlopt::LD_SLSQP, 2);
      solver.set_min_objective(objective, &point);
      for (auto& p : constraints) solver.add_inequality_constraint(halfspace, &p, kTolerance);
      solver.set_xtol_abs(1e-10);
      solver.set_ftol_abs(1e-12);
      solver.set_maxeval(60);
      double remaining = std::chrono::duration<double>(deadline - Clock::now()).count();
      if (remaining <= 0) return {false, {}, "solver_timeout"};
      solver.set_maxtime(remaining);
      std::vector<double> x{point.x(), point.y()};
      double cost = 0;
      const auto status = solver.optimize(x, cost);
      if (status == nlopt::MAXTIME_REACHED || Clock::now() >= deadline)
        return {false, {}, "solver_timeout"};
      if (status < nlopt::SUCCESS || status > nlopt::XTOL_REACHED || !std::isfinite(cost))
        return {false, {}, "solver_failed"};
      point = Vec(x[0], x[1]);
      if (!feasible()) return {false, {}, "solver_residual"};
    }
  } catch (const std::exception&) {
    return {false, {}, "solver_exception"};
  }
  return {true, std::move(out), {}};
}

namespace {
// For a moving end the first/last three fixed controls also depend on their
// neighboring knots. Keep those intervals unchanged to preserve the boundary
// position, velocity and acceleration. Repeated end controls encode rest.
bool stretchTime(Spline& s, double ratio) {
  const size_t n = s.points.size();
  const bool moving_start = s.points[0] != s.points[1] || s.points[1] != s.points[2];
  const bool moving_end = s.points[n-1] != s.points[n-2] || s.points[n-2] != s.points[n-3];
  const double left = moving_start ? s.knots[5] : 0;
  const double right = moving_end ? s.knots[n-2] : s.knots[n];
  if (!std::isfinite(ratio) || ratio <= 1 || left >= right) return false;
  for (double& t : s.knots) {
    if (moving_start && t <= left) continue;
    const double change = ((moving_end ? std::min(t, right) : t) - left) * (ratio - 1);
    t += change;
    if (!std::isfinite(t)) return false;
  }
  return true;
}
}  // namespace

SplineResult optimize(Spline seed, const Vehicle& vehicle, double initial_yaw,
                      const Rebuild& rebuild, bool allow_retime, Deadline deadline) {
  if (seed.points.size() < 4 || seed.knots.size() != seed.points.size() + 4 ||
      !std::isfinite(initial_yaw) || !std::is_sorted(seed.knots.begin(), seed.knots.end()) ||
      seed.knots[3] != 0 || seed.knots[seed.points.size()] <= 0 ||
      !std::all_of(seed.points.begin(), seed.points.end(), [](const Vec& p) { return p.allFinite(); }) ||
      !std::all_of(seed.knots.begin(), seed.knots.end(), [](double t) { return std::isfinite(t); }))
    return {false, {}, "invalid_seed"};
  seed.yaw.clear();
  try {
    for (int round = 0; round <= 3; ++round) {
      if (Clock::now() >= deadline) return {false, {}, "deadline"};
      std::vector<Cell> cells;
      if (!rebuild(seed, cells)) return {false, {}, "corridor"};
      auto support = assemble(seed, cells);
      if (!support.ok) return {false, {}, support.reason};
      auto result = solveSpatial(seed, support, deadline);
      if (!result.ok) return result;
      auto& path = result.spline;
      if (path.points != seed.points) {
        cells.clear();
        if (Clock::now() >= deadline || !rebuild(path, cells))
          return {false, {}, "changed_corridor"};
        const auto updated = assemble(path, cells);
        if (!updated.ok) return {false, {}, updated.reason};
        for (size_t i = 0; i < path.points.size(); ++i) {
          for (const auto& p : updated.limits[i]) {
            if (p.n.dot(path.points[i]) > p.b + kTolerance)
              return {false, {}, "changed_support"};
          }
        }
      }
      auto check = checkVehicle(path, vehicle, initial_yaw, deadline);
      if (Clock::now() >= deadline) return {false, {}, "deadline"};
      if (check.ok) {
        path.yaw = std::move(check.yaw);
        return result;
      }
      if (allow_retime && round < 3 && stretchTime(path, check.stretch)) {
        seed = std::move(path);
        continue;
      }
      return {false, {}, check.reason};
    }
  } catch (const std::exception&) {
    return {false, {}, "rebuild_exception"};
  }
  return {false, {}, "retime_limit"};
}
}  // namespace tgh
