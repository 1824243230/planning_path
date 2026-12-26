#include <gtest/gtest.h>
#include <path_searching/jump_point_search.h>

namespace {
double distance_map[16][16];
}

// Exercise the production jump recursion against a static distance field.
double fast_planner::EDTEnvironment::evaluateCoarseEDT(Eigen::Vector3d& p, double time, bool plane) {
  EXPECT_TRUE(plane);
  EXPECT_DOUBLE_EQ(-1., time);
  if (!(p.x() > 0. && p.x() < 16. && p.y() > 0. && p.y() < 16.)) {
    ADD_FAILURE() << "outside distance field " << p.transpose();
    return 0.;
  }
  return distance_map[int(p.x())][int(p.y())];
}

namespace {
using fast_planner::JumpPointSearch;
using Eigen::Vector2d;
using Eigen::Vector3d;

class Jps : public testing::Test {
 protected:
  JumpPointSearch planner;
  void SetUp() override {
    for (auto& row : distance_map) std::fill_n(row, 16, 1.);
    planner.setEnvironment(std::make_shared<fast_planner::EDTEnvironment>());
    planner.origin_.setZero();
    planner.map_size_3d_.setConstant(16.);
    planner.fail_sign_.setConstant(17.);
    planner.resolution_ = planner.inv_resolution_ = 1.;
    planner.lambda_heu_ = planner.tie_breaker_ = 1.;
    for (int x : {1, 0, -1})
      for (int y : {1, 0, -1})
        if (x || y) planner.expand_motions_.emplace_back(x, y);
  }
};

TEST_F(Jps, forced_neighbors_require_clearance) {
  const Vector2d p(2.5, 2.5);
  auto check = [&](Vector2d motion, int sx, int sy, int fx, int fy) {
    distance_map[sx][sy] = .1;
    for (double d : {-.1, 0., .1, .2, 1.}) {
      distance_map[fx][fy] = d;
      EXPECT_EQ(d >= .2, planner.detectForceNeighbor(p, motion));
    }
    distance_map[sx][sy] = 1.;
    EXPECT_FALSE(planner.detectForceNeighbor(p, motion));
  };
  check({1, 0}, 2, 3, 3, 3);
  check({1, 0}, 2, 1, 3, 1);
  check({0, 1}, 3, 2, 3, 3);
  check({0, 1}, 1, 2, 1, 3);
  check({1, 1}, 1, 2, 1, 3);
  check({1, 1}, 2, 1, 3, 1);
  EXPECT_FALSE(planner.detectForceNeighbor({.5, .5}, {1, 0}));
}

TEST_F(Jps, empty_single_and_joined_paths) {
  planner.arrangePath();
  EXPECT_TRUE(planner.getJpsPathPoints().empty());
  EXPECT_TRUE(planner.getJpsPathDistance().empty());
  planner.setZ(.5);
  planner.arrangePath({{2., 3., .5}});
  EXPECT_EQ(planner.getJpsPath(), planner.getJpsPathPoints());
  EXPECT_EQ(std::vector<double>{0.}, planner.getJpsPathDistance());
  planner.arrangePath({{2., 3., .5}, {4., 3., .5}, {4., 4., .5}});
  EXPECT_EQ((std::vector<double>{3., 2., 1., 0.}), planner.getJpsPathDistance());
}

TEST_F(Jps, capacity_and_world_boundaries) {
  for (int count : {0, 1, 2}) {
    planner.reset();
    planner.path_node_pool_.resize(count);
    const int result = planner.search({1.5, 1.5, .5}, {4.5, 1.5, .5}, false, -1.);
    EXPECT_EQ(count == 2 ? JumpPointSearch::REACH_END : JumpPointSearch::NO_PATH, result);
    EXPECT_EQ(count, planner.use_node_num_);
  }
  planner.arrangePath();
  ASSERT_FALSE(planner.getJpsPathPoints().empty());
  EXPECT_EQ(JumpPointSearch::NO_PATH, planner.search({15.5, 1.5, .5}, {16., 1.5, .5}, false, -1.));
  EXPECT_TRUE(planner.getJpsPathPoints().empty());
  EXPECT_EQ(0, planner.use_node_num_);
  for (double resolution : {0., -1., double(NAN), double(INFINITY)}) {
    planner.resolution_ = resolution;
    EXPECT_EQ(JumpPointSearch::NO_PATH, planner.search({1.5, 1.5, .5}, {4.5, 1.5, .5}, false, -1.));
  }
}

TEST_F(Jps, tolerance_cannot_bypass_clearance) {
  planner.path_node_pool_.resize(4);
  for (int x : {1, 2}) {
    distance_map[x][1] = .1;
    EXPECT_EQ(JumpPointSearch::NO_PATH, planner.search({1.5, 1.5, .5}, {2.5, 1.5, .5}, false, -1.));
    distance_map[x][1] = 1.;
  }
}

TEST_F(Jps, relaxed_jump_precedes_a_costlier_goal) {
  planner.path_node_pool_.resize(256);
  distance_map[1][2] = distance_map[10][10] = distance_map[10][12] = 0.;
  ASSERT_EQ(JumpPointSearch::REACH_END,
            planner.search({1.5, 1.5, .5}, {14.5, 14.5, .5}, false, -1.));
  const double score = planner.path_nodes_.back()->f_score;
  for (const auto& node : planner.path_node_pool_) {
    if (node.node_state == IN_OPEN_SET) { EXPECT_LE(score, node.f_score); }
  }
}
}  // namespace
