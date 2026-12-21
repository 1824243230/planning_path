#include "spline_fixture.h"
#include <nlopt.h>

namespace {
enum class Fault { None, Exception, Timeout, EvaluationLimit, Residual, Nonfinite };
Fault fault = Fault::None;
int calls = 0;

extern "C" nlopt_result __real_nlopt_optimize(nlopt_opt, double*, double*);
extern "C" nlopt_result __wrap_nlopt_optimize(nlopt_opt solver, double* x, double* cost) {
  ++calls;
  if (fault == Fault::None) return __real_nlopt_optimize(solver, x, cost);
  *cost = 0;
  if (fault == Fault::Exception) return NLOPT_FAILURE;  // nlopt.hpp throws.
  if (fault == Fault::Residual) return NLOPT_XTOL_REACHED;  // x is still outside.
  x[0] = 0.30;  // Feasible but an interrupted solve must still be rejected.
  if (fault == Fault::Timeout) return NLOPT_MAXTIME_REACHED;
  if (fault == Fault::EvaluationLimit) return NLOPT_MAXEVAL_REACHED;
  x[0] = NAN;
  return NLOPT_SUCCESS;
}
}  // namespace

namespace tgh {
TEST(NLoptFaults, vehicle_bounds) {
  auto seed = uniform({{0,0},{.1,0},{.2,0},{.6,0},{.4,0},{.5,0},{.6,0}});
  auto map = [](const Spline&, std::vector<Cell>& cells) {
    cells = {strip(-1,0.31), Cell{}, Cell{}, Cell{}};
    return true;
  };
  auto run = [&] { return optimize(seed, Vehicle{}, 0, map, false, deadline()); };
  fault = Fault::None;
  calls = 0;
  auto first = run();
  ASSERT_TRUE(first.ok) << first.reason;
  ASSERT_EQ(1, calls);
  for (auto scenario : {Fault::Exception, Fault::Timeout, Fault::EvaluationLimit,
                        Fault::Residual, Fault::Nonfinite}) {
    SCOPED_TRACE(static_cast<int>(scenario));
    calls = 0;
    fault = scenario;
    auto r = run();
    ASSERT_EQ(1, calls);
    EXPECT_FALSE(r.ok);
    EXPECT_FALSE(r.reason.empty());
    EXPECT_TRUE(r.spline.points.empty());
    EXPECT_TRUE(r.spline.knots.empty());
    EXPECT_TRUE(r.spline.yaw.empty());
  }
}
}  // namespace tgh
