#include <gtest/gtest.h>
#include <path_searching/astar_2D.h>
#include <functional>

// Only the legacy searches are linked here. Supply a deterministic distance
// field so both searches see the same obstacles without any ROS callbacks.
namespace {
std::function<double(const Eigen::Vector3d&, double)> clearance;
}
double fast_planner::EDTEnvironment::evaluateCoarseEDT(Eigen::Vector3d& p, double time, bool) {
  return clearance ? clearance(p, time) : 10.;
}
void SDFMap::getRegion(Eigen::Vector3d&, Eigen::Vector3d&) {
  FAIL() << "This fixture configures the map bounds directly";
}

namespace {
using fast_planner::Astar;
using fast_planner::Astar2D;
using Eigen::Vector3d;

template <typename Planner>
void configure(Planner& planner) {
  clearance = {};
  planner.allocate_num_ = 2048;
  planner.path_node_pool_.resize(planner.allocate_num_);
  planner.setEnvironment(std::make_shared<fast_planner::EDTEnvironment>());
  planner.origin_.setZero();
  planner.map_size_3d_.setConstant(8.);
  planner.resolution_ = planner.inv_resolution_ = 1.;
  planner.time_resolution_ = .25;
  planner.inv_time_resolution_ = 4.;
  planner.lambda_heu_ = planner.tie_breaker_ = 1.;
  planner.margin_ = .1;
  planner.use_node_num_ = 0;
}

template <typename Planner>
int search(Planner& planner, const Vector3d& a, const Vector3d& b,
           bool dynamic = false, double time = -1.) {
  if constexpr (std::is_same_v<Planner, Astar>)
    return planner.search(a, b, dynamic, time);
  else
    return planner.search(a, b, .1, dynamic, time);
}

template <typename Planner>
void checkSearch() {
  Planner planner;
  configure(planner);
  constexpr double start = 123.75;
  const Vector3d a(1.5, 2.5, 2.5), b(5.5, 2.5, 2.5);
  for (bool dynamic : {true, false}) {
    ASSERT_EQ(Planner::REACH_END, search(planner, a, b, dynamic, start));
    ASSERT_GT(planner.getPath().size(), 2u);
    const auto nodes = planner.getVisitedNodes();
    EXPECT_EQ(planner.use_node_num_, nodes.size());
    for (auto* node : nodes) {
      if (dynamic) {
        const int index = int(std::floor((node->time - start) / .25));
        EXPECT_EQ(index, node->time_idx);
        if (node->parent) { EXPECT_DOUBLE_EQ(node->parent->time + 1., node->time); }
        ASSERT_EQ(node, planner.expanded_nodes_.find(node->index, index));
      } else {
        ASSERT_EQ(node, planner.expanded_nodes_.find(node->index));
      }
    }
  }
  planner.reset();
  EXPECT_TRUE(planner.getVisitedNodes().empty());
}

TEST(GridAstar, space_and_time_keys_3d) { checkSearch<Astar>(); }
TEST(GridAstar, space_and_time_keys_2d) { checkSearch<Astar2D>(); }

template <typename Planner>
void checkBounds() {
  Planner planner;
  configure(planner);
  for (double offset : {-4., 10.}) {
    planner.origin_.setConstant(offset);
    const Vector3d a = planner.origin_ + Vector3d(1.5, 2.5, 2.5);
    const Vector3d b = a + Vector3d(5., 0., 0.);
    EXPECT_EQ(Planner::REACH_END, search(planner, a, b));
    for (const auto* node : planner.getVisitedNodes()) {
      EXPECT_TRUE((node->position.array() > offset).all());
      EXPECT_TRUE((node->position.array() < offset + 8.).all());
    }
    // The one-cell termination tolerance must not admit out-of-map goals.
    Vector3d outside = b;
    outside.x() = offset + 8.;
    EXPECT_EQ(Planner::NO_PATH, search(planner, a, outside));
    EXPECT_TRUE(planner.getPath().empty());
    EXPECT_TRUE(planner.getVisitedNodes().empty());
    EXPECT_EQ(Planner::NO_PATH, search(planner, outside, b));
  }
}
TEST(GridAstar, translated_bounds) { checkBounds<Astar2D>(); checkBounds<Astar>(); }

template <typename Planner>
void checkArrival() {
  Planner planner;
  configure(planner);
  const Vector3d a(1.5, 2.5, 2.5), b(5.5, 2.5, 2.5);
  clearance = [](const Vector3d&, double time) { return time == 124.75 ? 0. : 10.; };
  // The entire field is blocked for one instant. A move arriving then
  // and a search starting then are both invalid, even at different cells.
  EXPECT_EQ(Planner::NO_PATH, search(planner, a, b, true, 123.75));
  EXPECT_EQ(Planner::NO_PATH, search(planner, a, b, true, 124.75));
  EXPECT_EQ(Planner::REACH_END, search(planner, a, b, true, 125.75));
  EXPECT_EQ(Planner::REACH_END, search(planner, a, b, false, 123.75));
  // With no explicit timestamp, prediction starts at zero. The other
  // cells are blocked at departure and clear when the first step arrives.
  clearance = [a](const Vector3d& p, double time) { return time == 0. && p != a ? 0. : 10.; };
  ASSERT_EQ(Planner::REACH_END, search(planner, a, b, true));
  EXPECT_DOUBLE_EQ(0., planner.path_nodes_.front()->time);
  EXPECT_DOUBLE_EQ(1., planner.path_nodes_.at(1)->time);
}
TEST(GridAstar, collision_at_arrival_time) { checkArrival<Astar2D>(); checkArrival<Astar>(); }

template <typename Planner>
void checkNearGoal() {
  Planner planner;
  configure(planner);
  const Vector3d a(1.5, 2.5, 2.5), b(2.5, 2.5, 2.5);
  for (const auto& blocked : {a, b}) {
    clearance = [blocked](const Vector3d& p, double) { return p == blocked ? 0. : 10.; };
    EXPECT_EQ(Planner::NO_PATH, search(planner, a, b));
  }
  clearance = [](const Vector3d&, double time) { return time == 12.5 ? 0. : 10.; };
  EXPECT_EQ(Planner::NO_PATH, search(planner, a, a, true, 12.5));
  EXPECT_EQ(Planner::REACH_END, search(planner, a, a, true, 13.5));
}
TEST(GridAstar, tolerance_cannot_bypass_clearance) { checkNearGoal<Astar2D>(); checkNearGoal<Astar>(); }

template <typename Planner>
void checkImprovements() {
  Planner planner;
  configure(planner);
  planner.map_size_3d_ = Vector3d(12., 12., 1.);
  // On this single layer several diagonal discoveries have a cheaper
  // predecessor later. The goal must never jump ahead of those entries.
  clearance = [](const Vector3d& p, double) {
    const int x = int(p.x()), y = int(p.y());
    return (x == 1 && (y == 4 || y == 6)) || (x == 8 && (y == 3 || y == 4)) ||
           (x == 9 && y == 1) ? 0. : 10.;
  };
  ASSERT_EQ(Planner::REACH_END, search(planner, {1.5, 1.5, .5}, {10.5, 10.5, .5}));
  const double score = planner.path_nodes_.back()->f_score;
  int closed = 0;
  for (const auto* node : planner.getVisitedNodes()) {
    if (node->node_state == IN_OPEN_SET) { EXPECT_LE(score, node->f_score); }
    if (node->node_state == IN_CLOSE_SET) ++closed;
  }
  EXPECT_EQ(closed, planner.iter_num_);
}
TEST(GridAstar, lower_cost_reorders_open_nodes) { checkImprovements<Astar2D>(); checkImprovements<Astar>(); }

TEST(GridAstar, fractional_diagonal_lengths) {
  Astar grid;
  Astar2D plane;
  grid.allocate_num_ = plane.allocate_num_ = 0;
  grid.tie_breaker_ = plane.tie_breaker_ = 1.;
  const Vector3d a = Vector3d::Zero(), b(.25, .5, .75);
  EXPECT_NEAR(.25 * (std::sqrt(3.) + std::sqrt(2.) + 1.), grid.getDiagHeu(a,b), 1e-12);
  EXPECT_NEAR(.25 * (std::sqrt(2.) + 1.), plane.getDiagHeu(a,b), 1e-12);
  EXPECT_DOUBLE_EQ(0., plane.getDiagHeu(a,a));
  EXPECT_DOUBLE_EQ(0., grid.getDiagHeu(a,a));
}
}  // namespace
