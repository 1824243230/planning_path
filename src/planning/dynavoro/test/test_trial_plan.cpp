#include <gtest/gtest.h>
#include <dvr/voronoi_layer.h>
#include <ros/publication.h>
#include <ros/topic_manager.h>

namespace DynaVoro {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

// Check the legacy state independently of the public trial result.
struct TrialState {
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
        for (const auto& edge : entry.second->neighbors) EXPECT_FALSE(edge.expired());
      }
  }
};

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
