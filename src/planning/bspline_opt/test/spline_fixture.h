#pragma once
#include <gtest/gtest.h>
#include <bspline_opt/corridor_optimizer.h>

namespace tgh {
inline Spline uniform(std::vector<Vec> points, double step = 1) {
  Spline s;
  s.points = std::move(points);
  for (int k = -3; k <= static_cast<int>(s.points.size()); ++k)
    s.knots.push_back(step * k);
  return s;
}

inline Cell strip(double lo, double hi) {
  return Cell{{Plane{Vec(-1, 0), -lo}, Plane{Vec(1, 0), hi}}};
}

inline bool openMap(const Spline& s, std::vector<Cell>& cells) {
  for (size_t i = 3; i < s.points.size(); ++i)
    if (s.knots[i] < s.knots[i + 1]) cells.emplace_back();
  return true;
}

inline auto deadline() { return std::chrono::steady_clock::now() + std::chrono::seconds(1); }
}  // namespace tgh
