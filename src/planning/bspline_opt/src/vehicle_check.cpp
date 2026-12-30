#include <bspline_opt/corridor_optimizer.h>

#include <algorithm>
#include <cmath>

namespace tgh {
namespace {
constexpr double kTiny = 1e-10;
using Velocities = std::array<Vec, 3>;

double cross(const Vec& a, const Vec& b) {
  return a.x() * b.y() - a.y() * b.x();
}

// A straight span must keep the sign of its first nonzero tangent. Check
// the exact minimum before subdivision can split the curve at a reversal.
bool forward(const Velocities& v) {
  const auto first = std::find_if(v.begin(), v.end(), [](const Vec& u) {
    return u.norm() > kTiny;
  });
  if (first == v.end()) return false;
  const Vec axis = first->normalized();
  const double a = v[0].dot(axis), b = v[1].dot(axis), c = v[2].dot(axis);
  double minimum = std::min(a, c);
  if (b < minimum) minimum = (a*c - b*b) / (a - 2*b + c);
  return minimum >= -kTiny;
}

struct Segment {
  double begin, end;
  Velocities v;
  bool holding;
  double heading;

  Vec velocity(double u) const {
    return (1-u)*(1-u)*v[0] + 2*u*(1-u)*v[1] + u*u*v[2];
  }
};

double unwrap(double from, const Vec& dir) {
  return from + std::remainder(std::atan2(dir.y(), dir.x()) - from, 2 * M_PI);
}

struct Interval {
  double lo = INFINITY, hi = -INFINITY;

  void include(double value) {
    lo = std::min(lo, value);
    hi = std::max(hi, value);
  }

  Interval operator*(const Interval& b) const {
    Interval result;
    for (double x : {lo, hi}) for (double y : {b.lo, b.hi}) result.include(x * y);
    return result;
  }
};

struct Proof {
  const Vehicle& car;
  Deadline deadline;
  double stretch = 1;
  std::string reason;

  bool reject(const char* why) {
    reason = why;
    return false;
  }

  void delay(double factor, const char* why) {
    if (factor > stretch + kTiny) {
      stretch = factor;
      reason = why;
    }
  }

  // V is a quadratic Bezier velocity, A is linear, J is constant. Convex
  // hull bounds apply to V and A separately. Bounding all pairwise products
  // encloses their dot and cross products over the complete interval.
  bool certify(const Velocities& v, double dt, const Vec& jerk, unsigned depth = 0) {
    if (std::chrono::steady_clock::now() >= deadline) return reject("deadline");
    const Vec left = (v[0] + v[1]) / 2, right = (v[1] + v[2]) / 2;
    const Vec mid = (left + right) / 2;
    const Vec a0 = 2 * (v[1] - v[0]) / dt, a1 = 2 * (v[2] - v[1]) / dt;
    if (!jerk.allFinite()) return reject("nonfinite_jerk");
    const double upper = std::max({v[0].norm(), v[1].norm(), v[2].norm()});
    const double acc = std::max(a0.norm(), a1.norm());
    if (!std::isfinite(upper) || !std::isfinite(acc) || upper <= kTiny)
      return reject("indeterminate_motion");
    delay(std::sqrt(acc / car.max_acc), "acceleration");

    const Vec axis = mid.normalized();
    double lower = upper;
    Interval turn, dot, turn_derivative;
    for (const auto& velocity : v) {
      lower = std::min(lower, velocity.dot(axis));
      turn_derivative.include(cross(velocity, jerk));
      for (const auto& a : {a0, a1}) {
        turn.include(cross(velocity, a));
        dot.include(velocity.dot(a));
      }
    }
    const double c = std::max(std::abs(turn.lo), std::abs(turn.hi));
    const bool straight = c <= 1e-12 * upper * upper / dt;
    if (straight && !forward(v)) return reject("heading_reversal");
    // A zero endpoint on a non-collinear quadratic velocity has unbounded
    // curvature on its moving side. Straight stops require no division.
    if (!straight && (v[0].norm() <= kTiny || v[2].norm() <= kTiny))
      return reject("singular_turn");

    const double L = car.wheel_base;
    const Velocities samples{v[0], mid, v[2]};
    const Velocities accelerations{a0, (a0 + a1) / 2, a1};
    for (int j = 0; j < 3; ++j) {
      const Vec& speed = samples[j];
      const double r = speed.norm();
      if (r > car.max_vel + kTiny) delay(upper / car.max_vel, "speed");
      if (straight) continue;
      if (r <= kTiny) return reject("singular_turn");
      const Vec& a = accelerations[j];
      const double turn = cross(speed, a);
      if (std::abs(turn) * car.radius() > r*r*r * (1 + kTiny)) return reject("curvature");
      // delta' = L*r*((V x J)*r^2 - 3*(V x A)*(V . A)) / (r^6 + L^2*(V x A)^2)
      const double rate = L * r * std::abs(cross(speed, jerk)*r*r - 3*turn*speed.dot(a))
                          / (std::pow(r, 6) + L*L*turn*turn);
      if (!std::isfinite(rate)) return reject("nonfinite_rate");
      delay(rate / car.steering_rate, "steering_rate");
    }
    if (stretch > 1) return true;  // A changed time vector must be certified anew.
    const bool speed_ok = upper <= car.max_vel + kTiny;
    if (straight && speed_ok && lower >= -kTiny && mid.norm() > kTiny) return true;
    if (lower > kTiny && speed_ok && c * car.radius() <= std::pow(lower, 3) * (1+kTiny)) {
      const double floor_c = std::max({0.0, turn.lo, -turn.hi});
      // Preserve signs until subtracting both terms. Taking absolute values
      // separately need not converge to the actual rate under subdivision.
      const Interval lhs = turn_derivative * Interval{lower*lower, upper*upper};
      const Interval rhs = turn * dot;
      const double numerator = std::max(std::abs(lhs.lo - 3*rhs.hi),
                                        std::abs(lhs.hi - 3*rhs.lo));
      const double rate = L * upper * numerator
                          / (std::pow(lower, 6) + L*L*floor_c*floor_c);
      if (rate <= car.steering_rate + kTiny) return true;
    }
    if (depth >= 16) return reject("unresolved_interval");
    return certify({v[0],left,mid}, dt/2, jerk, depth+1) &&
           certify({mid,right,v[2]}, dt/2, jerk, depth+1);
  }
};

bool valid(const Vehicle& car) {
  for (double x : {car.wheel_base, car.max_vel, car.max_acc, car.steering, car.steering_rate})
    if (!std::isfinite(x) || x <= 0) return false;
  return car.steering < M_PI_2;
}
}  // namespace

VehicleCheck checkVehicle(const Spline& s, const Vehicle& car, double initial_yaw,
                          Deadline deadline) {
  const size_t n = s.points.size();
  const auto& t = s.knots;
  if (!valid(car) || !std::isfinite(initial_yaw) || n < 4 || t.size() != n + 4 ||
      t[3] != 0 || t[n] <= 0 || !std::is_sorted(t.begin(), t.end()) ||
      !std::all_of(t.begin(), t.end(), [](double x) { return std::isfinite(x); }))
    return {false, "invalid_input"};

  // Derivative control polygons of a nonuniform cubic and of its derivative.
  std::vector<Vec> v(n-1), a(n-2);
  for (size_t i = 0; i < n-1; ++i) {
    const double dt = t[i+4] - t[i+1];
    if (dt <= kTiny) return {false, "velocity_denominator"};
    v[i] = 3 * (s.points[i+1] - s.points[i]) / dt;
    if (!v[i].allFinite()) return {false, "nonfinite_velocity"};
  }
  for (size_t i = 0; i < n-2; ++i) {
    const double dt = t[i+4] - t[i+2];
    if (dt <= kTiny) return {false, "acceleration_denominator"};
    a[i] = 2 * (v[i+1] - v[i]) / dt;
    if (!a[i].allFinite()) return {false, "nonfinite_acceleration"};
  }

  Proof proof{car, deadline};
  std::vector<Segment> segments;
  double steering = 0;
  double heading = initial_yaw;
  for (size_t i = 0; i < n-3; ++i) {
    if (std::chrono::steady_clock::now() >= deadline) return {false, "deadline"};
    const double dt = t[i+4] - t[i+3];
    if (dt == 0) continue;
    if (dt < kTiny) return {false, "short_span"};
    // The middle Bezier velocity is v[i+1]. Its endpoint differences are
    // exactly half the span length times the two acceleration controls.
    Velocities q{v[i+1] - 0.5 * dt * a[i], v[i+1], v[i+1] + 0.5 * dt * a[i+1]};
    bool holding = v[i].isZero(0) && v[i+1].isZero(0) && v[i+2].isZero(0);
    segments.push_back({t[i+3], t[i+4], q, holding, heading});
    if (holding) {
      steering = 0;
      continue;
    }
    for (auto& u : q) {
      if (u.norm() <= kTiny) continue;
      if (std::abs(unwrap(heading, u) - heading) > 1e-5)
        return {false, "heading_jump"};
      break;
    }
    // The cubic has constant jerk throughout the span, including subspans.
    if (!proof.certify(q, dt, (a[i+1] - a[i]) / dt)) return {false, proof.reason};
    const auto angle = [&](const Vec& velocity, const Vec& acc) {
      const double speed = velocity.norm();
      return speed <= kTiny ? 0.0
          : std::atan(car.wheel_base * cross(velocity, acc) / std::pow(speed, 3));
    };
    if (segments.size() > 1 && std::abs(steering - angle(q[0], a[i])) > 1e-6)
      return {false, "steering_jump"};
    steering = angle(q[2], a[i+1]);
    for (int j : {2,1,0}) {
      if (q[j].norm() <= kTiny) continue;
      heading = unwrap(heading, q[j]);
      break;
    }
  }
  if (proof.stretch > 1) return {false, proof.reason, proof.stretch};

  VehicleCheck result;
  result.ok = true;
  const double step = t[n] / (n - 3);
  size_t span = 0;
  heading = initial_yaw;
  for (size_t i = 0; i < n; ++i) {
    const double time = std::clamp((static_cast<double>(i)-1) * step, 0., t[n]);
    while (span+1 < segments.size() && time > segments[span].end) ++span;
    const auto& segment = segments[span];
    const auto velocity = segment.velocity((time-segment.begin)/(segment.end-segment.begin));
    if (velocity.norm() > kTiny) heading = unwrap(heading, velocity);
    else if (segment.holding) heading = segment.heading;
    result.yaw.push_back(heading);
  }
  // Uniform cubic endpoint weights are (1,4,1)/6. Reflect only the
  // exterior controls to interpolate the first and last headings.
  auto& yaw = result.yaw;
  yaw.front() = 2 * yaw[1] - yaw[2];
  yaw.back() = 2 * yaw[n-2] - yaw[n-3];
  return result;
}
}  // namespace tgh
