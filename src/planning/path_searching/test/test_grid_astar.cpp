#include <gtest/gtest.h>
#include <path_searching/astar_2D.h>

// Only the legacy grid searches are linked into this test. Use free space
// to isolate node identity from obstacle prediction and ROS callbacks.
double fast_planner::EDTEnvironment::evaluateCoarseEDT(Eigen::Vector3d&, double, bool) {
  return 10.;
}
void SDFMap::getRegion(Eigen::Vector3d&, Eigen::Vector3d&) {
  FAIL() << "This fixture configures the map bounds directly";
}

namespace {
using fast_planner::Astar;
using fast_planner::Astar2D;
using Eigen::Vector3d;

template <typename Planner>
void checkSearch() {
  Planner planner;
  planner.allocate_num_ = 2048;
  for (int i = 0; i < planner.allocate_num_; ++i)
    planner.path_node_pool_.push_back(new fast_planner::Node);
  planner.setEnvironment(std::make_shared<fast_planner::EDTEnvironment>());
  planner.origin_.setZero();
  planner.map_size_3d_.setConstant(8.);
  planner.resolution_ = planner.inv_resolution_ = 1.;
  planner.time_resolution_ = .25;
  planner.inv_time_resolution_ = 4.;
  planner.lambda_heu_ = planner.tie_breaker_ = 1.;
  planner.margin_ = .1;
  planner.use_node_num_ = 0;
  constexpr double start = 123.75;
  const Vector3d a(1.5, 2.5, 2.5), b(5.5, 2.5, 2.5);
  for (bool dynamic : {true, false}) {
    planner.reset();
    int result;
    if constexpr (std::is_same_v<Planner, Astar>)
      result = planner.search(a, b, dynamic, start);
    else
      result = planner.search(a, b, .1, dynamic, start);
    ASSERT_EQ(Planner::REACH_END, result);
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
