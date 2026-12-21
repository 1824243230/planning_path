#pragma once

#include <plan_env/corridor.h>

#include <array>
#include <chrono>
#include <functional>
#include <string>
#include <vector>

namespace tgh {
using Deadline = std::chrono::steady_clock::time_point;

struct Spline {
  std::vector<Vec> points;
  std::vector<double> knots, yaw;
};

struct SplineResult {
  bool ok = false;
  Spline spline;
  std::string reason;
};

struct Span {
  double begin, end;
  std::array<size_t, 4> support;
};

struct Support {
  bool ok = false;
  std::string reason;
  std::vector<Span> spans;
  std::vector<std::vector<Plane>> limits;
  std::vector<bool> fixed;
};

// Cells correspond to nonzero cubic spans, in temporal order. An empty list of
// planes in a cell is an explicit unconstrained segment for the C0 comparison.
Support assemble(const Spline& seed, const std::vector<Cell>& cells);
SplineResult solveSpatial(const Spline& seed, const Support& support, Deadline deadline);

struct VehicleCheck {
  bool ok = false;
  std::string reason;
  double stretch = 1;
  std::vector<double> yaw;
};

VehicleCheck checkVehicle(const Spline& s, const Vehicle& vehicle, double initial_yaw,
                          Deadline deadline = Deadline::max());

using Rebuild = std::function<bool(const Spline&, std::vector<Cell>&)>;
SplineResult optimize(Spline seed, const Vehicle& vehicle, double initial_yaw,
                      const Rebuild& rebuild, bool allow_retime, Deadline deadline);
}  // namespace tgh
