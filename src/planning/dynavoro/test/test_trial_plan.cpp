#include <gtest/gtest.h>
#include <dvr/voronoi_layer.h>
#include <ros/publication.h>
#include <ros/topic_manager.h>

namespace DynaVoro {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

TEST(GraphSearch, ImprovedOpenNodePrecedesMoreExpensiveGoal) {
  using gvg::GraphNode;
  gvg::Planner planner;
  planner.init(std::make_shared<gvg::GVG>());
  const auto start = std::make_shared<GraphNode>(0, 0, GraphNode::Strong);
  const auto via = std::make_shared<GraphNode>(1, 0, GraphNode::Strong);
  const auto mid = std::make_shared<GraphNode>(2, 0, GraphNode::Strong);
  const auto goal = std::make_shared<GraphNode>(3, 0, GraphNode::Strong);
  // Initially the goal is cheaper than the detour to mid. Expanding via
  // lowers mid's score below the goal while both are still in OPEN.
  start->addNeighbor(via, {});
  start->addNeighbor(goal, {{0, 1}, {0, 2}, {1, 2}, {2, 2}, {3, 2}, {3, 1}});
  start->addNeighbor(mid, {{0, -1}, {0, -2}, {0, -3}, {1, -3}, {2, -3}, {2, -2}, {2, -1}});
  via->addNeighbor(mid, {});
  mid->addNeighbor(goal, {});
  const std::vector<IntPoint> best{start->pos, via->pos, mid->pos, goal->pos};
  ASSERT_TRUE(planner.serachPath(start, goal));
  EXPECT_EQ(best, planner.getPath());
  via->RemovedByPVS = true;
  ASSERT_TRUE(planner.serachPath(start, goal));
  EXPECT_EQ((std::vector<IntPoint>{start->pos, goal->pos}), planner.getPath());
  EXPECT_EQ(GraphNode::NOT_EXPAND_GVG, via->node_state);
  EXPECT_TRUE(via->parent.expired());
  via->RemovedByPVS = false;
  ASSERT_TRUE(planner.serachPath(start, goal));
  EXPECT_EQ(best, planner.getPath());
}

TEST(GraphSearch, ReturnsGeometryOfCheapestParallelEdge) {
  using gvg::GraphNode;
  gvg::Planner planner;
  planner.init(std::make_shared<gvg::GVG>());
  const auto start = std::make_shared<GraphNode>(0, 0, GraphNode::Strong);
  const auto goal = std::make_shared<GraphNode>(2, 0, GraphNode::Strong);
  start->addNeighbor(goal, {{0, 1}, {1, 1}, {2, 1}}, false);
  start->addNeighbor(goal, {{1, 0}}, false);
  ASSERT_TRUE(planner.serachPath(start, goal));
  EXPECT_EQ((std::vector<IntPoint>{{0, 0}, {1, 0}, {2, 0}}), planner.getFullPath());
}

// Check the legacy state independently of the public trial result.
struct TrialState {
  static void clearGraph(VoronoiLayer& layer) { layer.gvg_->getGraphs().clear(); }
  static void costmap(VoronoiLayer& layer, const nav_msgs::OccupancyGrid::ConstPtr& msg) {
    layer.costmapCB(msg);
  }

  static void checkLegacy(VoronoiLayer& layer) {
    const Eigen::Vector3d start(-3., 0., 0.), goal(-2., 1., 0.);
    layer.path_data_.save_file_stream.open("/dev/null");
    ASSERT_TRUE(layer.plan(start, goal));
    const auto previous = layer.last_best_path_;
    ASSERT_FALSE(previous.empty());
    ASSERT_EQ(layer.path_data_.iter_num, 1);
    ASSERT_EQ(layer.goal_last_, goal);
    ASSERT_TRUE(layer.plan(start, {4., 1., 0.}, 0., Clock::now() + 100ms));
    EXPECT_EQ(layer.last_best_path_, previous);
    EXPECT_EQ(layer.path_data_.iter_num, 1);
    EXPECT_EQ(layer.goal_last_, goal);
    layer.closeSaveFile();

    const auto node = std::make_shared<gvg::GraphNode>();
    node->pos = IntPoint(3, 3);
    const auto past = Clock::now();
    EXPECT_FALSE(layer.gvg_planner_->serachPath(node, node, &past));
    EXPECT_TRUE(layer.gvg_planner_->serachPath(node, node));
  }

  static void check(const VoronoiLayer& layer) {
    EXPECT_TRUE(layer.last_best_path_.empty());
    EXPECT_EQ(layer.goal_last_, Eigen::Vector3d(-100, -100, -100));
    EXPECT_EQ(layer.path_data_.iter_num, 0);
    EXPECT_FALSE(layer.path_data_.save_file_stream.is_open());
    EXPECT_TRUE(layer.gvg_updated_);
    for (const auto& graph : layer.gvg_->getGraphs())
      for (const auto& entry : graph) {
        EXPECT_FALSE(entry.second->RemovedByPVS);
        EXPECT_EQ(gvg::GraphNode::NOT_EXPAND_GVG, entry.second->node_state);
        EXPECT_TRUE(entry.second->parent.expired());
        for (const auto& edge : entry.second->neighbors) EXPECT_FALSE(edge.expired());
      }
  }
};

TEST(TrialPlan, EmptyGraphOnlyAllowsVisibleEndpoints) {
  ros::NodeHandle nh("~");
  VoronoiLayer layer(nh);
  std::vector<char> cells(120 * 100, 0);
  cells[50 * 120 + 60] = 1;
  ASSERT_TRUE(layer.update_by_occupancy_map(cells, 120, 100));
  TrialState::clearGraph(layer);
  const Eigen::Vector3d start(-3.05, 0., -1.), direct(-2.01, 1.02, 2.);
  ASSERT_TRUE(layer.plan(start, direct, 0., Clock::now() + 100ms));
  const auto paths = layer.getVoroPaths(1.);
  ASSERT_EQ(1u, paths.size());
  EXPECT_EQ((std::vector<Eigen::Vector3d>{{-3.05, 0., 1.}, {-2.01, 1.02, 1.}}), paths[0]);
  EXPECT_FALSE(layer.plan(start, {3., 0., 0.}, 0., Clock::now() + 100ms));
  EXPECT_TRUE(layer.getVoroPaths(0.).empty());
}

TEST(TrialPlan, ResizedEmptyMapReplacesPreviousDistances) {
  ros::NodeHandle nh("~");
  VoronoiLayer layer(nh);
  std::vector<char> cells(120 * 100, 0);
  cells[50 * 120 + 50] = 1;
  ASSERT_TRUE(layer.update_by_occupancy_map(cells, 120, 100));
  EXPECT_NEAR(.5, layer.getESDF(53, 54), 1e-6);
  // Same cell count, different stride. The old obstacle is gone and the
  // closest boundary is 49 cells from the center of the new map.
  cells[50 * 120 + 50] = 0;
  ASSERT_TRUE(layer.update_by_occupancy_map(cells, 100, 120));
  EXPECT_NEAR(4.9, layer.getESDF(50, 60), 1e-6);
  EXPECT_FALSE(layer.update_by_occupancy_map(cells, 100, 120));
}

TEST(TrialPlan, MixedOccupancySourcesShareChangesAcrossResize) {
  ros::NodeHandle nh("~");
  VoronoiLayer layer(nh);
  constexpr int w = 120, h = 100;
  constexpr int first = 40 * w + 50, second = 50 * w + 60;
  std::vector<char> cells(w * h, 0);
  cells[first] = 1;
  cells[second] = -1;
  ASSERT_TRUE(layer.update_by_occupancy_map(cells, w, h));
  EXPECT_EQ(0., layer.getESDF(first));
  EXPECT_GT(layer.getESDF(second), 0.);
  cells[second] = 0;
  EXPECT_FALSE(layer.update_by_occupancy_map(cells, w, h));

  auto msg = boost::make_shared<nav_msgs::OccupancyGrid>();
  msg->info.width = w;
  msg->info.height = h;
  msg->data.resize(w * h, 0);
  msg->data[first] = 1;
  msg->data[second] = -1;
  TrialState::costmap(layer, msg);
  EXPECT_GT(layer.getESDF(first), 0.);
  EXPECT_EQ(0., layer.getESDF(second));
  cells[first] = 0;
  cells[second] = 1;
  EXPECT_FALSE(layer.update_by_occupancy_map(cells, w, h));

  // Keep the same number of cells, but change the stride and input type.
  msg->info.width = h;
  msg->info.height = w;
  TrialState::costmap(layer, msg);
  EXPECT_EQ(0., layer.getESDF(second % h, second / h));
  EXPECT_GT(layer.getESDF(60, 50), 0.);
  EXPECT_FALSE(layer.update_by_occupancy_map(cells, h, w));
  cells[second] = 0;
  EXPECT_TRUE(layer.update_by_occupancy_map(cells, h, w));
  EXPECT_GT(layer.getESDF(second), 0.);
}

TEST(TrialPlan, LegacyPublicationAndHistory) {
  ros::NodeHandle nh("~");
  VoronoiLayer layer(nh);
  int publications = 0;
  auto observe = [&](const nav_msgs::Path::ConstPtr&) { ++publications; };
  auto raw = nh.subscribe<nav_msgs::Path>("/voronoi/path_topo", 10, observe);
  auto short_path = nh.subscribe<nav_msgs::Path>("/voronoi/path_short", 10, observe);
  std::vector<char> cells(120 * 100, 0);
  cells[25 * 120 + 55] = 1;
  ASSERT_TRUE(layer.update_by_occupancy_map(cells, 120, 100));
  TrialState::checkLegacy(layer);
  ros::spinOnce();
  EXPECT_EQ(publications, 2);
}

TEST(TrialPlan, NoSideEffectsOrStalePaths) {
  ros::NodeHandle nh("~");
  VoronoiLayer layer(nh);
  int publications = 0;
  auto observe = [&](const nav_msgs::Path::ConstPtr&) { ++publications; };
  auto raw = nh.subscribe<nav_msgs::Path>("/voronoi/path_topo", 10, observe);
  auto short_path = nh.subscribe<nav_msgs::Path>("/voronoi/path_short", 10, observe);
  std::vector<char> cells(120 * 100, 0);
  for (int y = 40; y <= 60; ++y)
    for (int x = 55; x <= 65; ++x) cells[y * 120 + x] = 1;
  ASSERT_TRUE(layer.update_by_occupancy_map(cells, 120, 100));
  const Eigen::Vector3d start(-3., 0., 0.), direct(-2., 1., 0.), detour(3., 0., 0.);
  // No /clock advances. Any visualisation sleep would hang the trial.
  ros::Time::setNow(ros::Time(1));
  ASSERT_TRUE(layer.plan(start, direct, 0., Clock::now() + 100ms));
  ASSERT_EQ(layer.getVoroPaths(0.).size(), 1u);
  TrialState::check(layer);
  EXPECT_FALSE(layer.plan(start, direct, 0., Clock::now()));
  EXPECT_TRUE(layer.getVoroPaths(0.).empty());
  EXPECT_FALSE(layer.plan(start, {1000., 0., 0.}, 0., Clock::now() + 100ms));
  const auto search = [&] { return layer.plan(start, detour, 0., Clock::now() + 100ms); };
  ASSERT_TRUE(search());
  auto paths = layer.getVoroPaths(0.);
  ASSERT_FALSE(paths.empty());
  EXPECT_LE(paths.size(), 3u);
  ASSERT_GT(paths.front().size(), 2u);
  EXPECT_FALSE(layer.plan(start, detour, 0., Clock::now()));
  EXPECT_TRUE(layer.getVoroPaths(0.).empty());
  ASSERT_TRUE(search());
  EXPECT_EQ(paths, layer.getVoroPaths(0.));
  TrialState::check(layer);
  ros::spinOnce();
  EXPECT_EQ(publications, 0);
}

TEST(TrialPlan, VisualizeCurrentGraphForLateSubscribers) {
  ros::NodeHandle nh("~");
  VoronoiLayer layer(nh);
  auto received = [](const auto& ready) {
    // Publishers hand serialized messages to the transport asynchronously.
    const auto limit = Clock::now() + 1s;
    while (!ready() && Clock::now() < limit) {
      ros::spinOnce();
      ros::WallDuration(.001).sleep();
    }
    return ready();
  };
  std_msgs::Float32MultiArray::ConstPtr runtime;
  auto timing = nh.subscribe<std_msgs::Float32MultiArray>("/egvg_runtime", 1,
      [&](const std_msgs::Float32MultiArray::ConstPtr& msg) { runtime = msg; });
  std::vector<char> cells(120 * 100, 0);
  cells[25 * 120 + 55] = 1;
  ASSERT_TRUE(layer.update_by_occupancy_map(cells, 120, 100));
  ASSERT_TRUE(received([&] { return bool(runtime); }));
  ASSERT_EQ(2u, runtime->data.size());
  for (float duration : runtime->data) {
    EXPECT_TRUE(std::isfinite(duration));
    EXPECT_GT(duration, 0.f);
  }
  // roscpp counts publish() calls even on an unconnected topic.
  for (const auto* topic : {"/voronoi/gridmap", "/voronoi/gridmap_occupy", "/voronoi/gvg_markers"}) {
    auto publication = ros::TopicManager::instance()->lookupPublication(topic);
    ASSERT_TRUE(publication);
    EXPECT_EQ(0u, publication->getSequence()) << topic;
  }
  nav_msgs::OccupancyGrid::ConstPtr grid, occupied;
  visualization_msgs::MarkerArray::ConstPtr markers;
  auto marker_sub = nh.subscribe<visualization_msgs::MarkerArray>("/voronoi/gvg_markers", 1,
      [&](const visualization_msgs::MarkerArray::ConstPtr& msg) { markers = msg; });
  // An unchanged map must still be displayed when a viewer connects.
  EXPECT_FALSE(layer.update_by_occupancy_map(cells, 120, 100));
  ASSERT_TRUE(received([&] { return bool(markers); }));
  EXPECT_EQ(0u, ros::TopicManager::instance()->lookupPublication("/voronoi/gridmap")->getSequence());
  marker_sub.shutdown();
  auto graph_sub = nh.subscribe<nav_msgs::OccupancyGrid>("/voronoi/gridmap", 1,
      [&](const nav_msgs::OccupancyGrid::ConstPtr& msg) { grid = msg; });
  auto occ_sub = nh.subscribe<nav_msgs::OccupancyGrid>("/voronoi/gridmap_occupy", 1,
      [&](const nav_msgs::OccupancyGrid::ConstPtr& msg) { occupied = msg; });
  EXPECT_FALSE(layer.update_by_occupancy_map(cells, 120, 100));
  ASSERT_TRUE(received([&] { return grid && occupied; }));
  EXPECT_EQ(cells.size(), grid->data.size());
  ASSERT_EQ(cells.size(), occupied->data.size());
  EXPECT_EQ(-1, occupied->data[25 * 120 + 55]);
}
}  // namespace DynaVoro

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "trial_plan");
  return RUN_ALL_TESTS();
}
