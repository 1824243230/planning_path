#include <gtest/gtest.h>
#include <plan_env/sdf_map.h>
#include <ros/callback_queue.h>
#include <ros/publication.h>
#include <ros/topic_manager.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2_msgs/TFMessage.h>

namespace {
using tgh::Vec;
using Points = std::vector<Eigen::Vector3d>;

int stateAt(const tgh::Snapshot& view, double x, double y = .05) {
  const auto& g = view->grid;
  return g.at(std::floor((x - g.origin.x()) / g.resolution),
              std::floor((y - g.origin.y()) / g.resolution));
}

Points target(double x) {
  return {{x, -.07, .6}, {x, .05, .6}, {x, .17, .6}};
}

class ResearchMap : public testing::Test {
 protected:
  ros::CallbackQueue callbacks;
  ros::NodeHandle node{"~"};
  std::unique_ptr<SDFMap> map;
  ros::Publisher clouds, transforms;
  const Vec origin{.05, .05};
  const std::string sensor_frame = "lidar";

  void SetUp() override {
    ros::Time::setNow(ros::Time(8));
    node.setCallbackQueue(&callbacks);
    clouds = node.advertise<sensor_msgs::PointCloud2>("/sdf_map/perception_data", 10);
    transforms = node.advertise<tf2_msgs::TFMessage>("/tf", 10);
    map.reset(new SDFMap(node));
    map->initMap();  // Must return even if the entire TF tree is absent.
    ASSERT_GT(clouds.getNumSubscribers(), 0u);
    send(8, origin, target(2), "missing_sensor");
    EXPECT_FALSE(view());
    // Wait for the transform subscription before starting this replay.
    const auto limit = ros::WallTime::now() + ros::WallDuration(1);
    while (!transforms.getNumSubscribers() && ros::WallTime::now() < limit)
      ros::WallDuration(.002).sleep();
    ASSERT_GT(transforms.getNumSubscribers(), 0u);
  }

  tgh::Snapshot view() { return map->snapshot(ros::Time::now().toSec(), .35); }

  void advance(double now) {
    ros::Time::setNow(ros::Time(now));
    callbacks.callAvailable(ros::WallDuration(.002));
  }

  // The map timer and in-process receipt use different queue turns.
  template <typename Ready>
  bool displayUntil(Ready ready) {
    for (int i = 0; i < 30 && !ready(); ++i) {
      advance(ros::Time::now().toSec() + .06);
      callbacks.callAvailable(ros::WallDuration(.002));
    }
    return ready();
  }

  // The mount is offset from the moving base and rotated 90 degrees.
  void pose(double stamp, Vec sensor) {
    tf2_msgs::TFMessage tree;
    tree.transforms.resize(2);
    auto& base = tree.transforms[0];
    base.header.stamp = ros::Time(stamp);
    base.header.frame_id = "world";
    base.child_frame_id = "base_link";
    base.transform.translation.x = sensor.x() - .2;
    base.transform.translation.y = sensor.y();
    base.transform.translation.z = .1;
    base.transform.rotation.w = 1;
    auto& lidar = tree.transforms[1];
    lidar.header.stamp = base.header.stamp;
    lidar.header.frame_id = "base_link";
    lidar.child_frame_id = sensor_frame;
    lidar.transform.translation.x = .2;
    lidar.transform.translation.z = .5;
    lidar.transform.rotation.z = lidar.transform.rotation.w = std::sqrt(.5);
    transforms.publish(tree);
  }

  double send(double stamp, Vec sensor, const Points& points, const std::string& frame = "") {
    sensor_msgs::PointCloud2Ptr scan(new sensor_msgs::PointCloud2);
    scan->header.frame_id = frame.empty() ? sensor_frame : frame;
    scan->header.stamp = ros::Time(stamp);
    scan->height = 1;
    sensor_msgs::PointCloud2Modifier fields(*scan);
    fields.setPointCloud2FieldsByString(1, "xyz");
    fields.resize(points.size());
    if (!points.empty()) {
      sensor_msgs::PointCloud2Iterator<float> x(*scan, "x"), y(*scan, "y"), z(*scan, "z");
      for (const auto& point : points) {
        *x = point.y() - sensor.y();
        *y = sensor.x() - point.x();
        *z = point.z() - .6;
        ++x;
        ++y;
        ++z;
      }
    }
    // Shared-pointer intraprocess publication queues the subscription before
    // returning. Only ROS callbacks run here, never the private map helpers.
    clouds.publish(scan);
    const auto begin = ros::WallTime::now();
    callbacks.callAvailable(ros::WallDuration(.002));
    return (ros::WallTime::now() - begin).toSec();
  }

  tgh::Snapshot replay(double stamp, Vec sensor, const Points& points) {
    advance(stamp + .01);
    pose(stamp, sensor);
    send(stamp, sensor, points);
    auto snapshot = view();
    if (snapshot) { EXPECT_NEAR(stamp, snapshot->stamp, 1e-9); }
    return snapshot;
  }
};

TEST_F(ResearchMap, track_world_cloud) {
  tgh::Snapshot first;
  for (int i = 0; i < 5; ++i) {
    const double stamp = 10 + .1 * i;
    const Vec sensor(-2 + .05 * i, .05);
    advance(stamp + .1);
    if (i == 0) pose(stamp, sensor);
    // A lookup at the latest time instead of the cloud stamp is 5 cm off.
    pose(stamp + .1, sensor + Vec(.05, 0));
    ros::WallDuration(.003).sleep();
    send(stamp, sensor, target(.1 * i));
    auto current = view();
    ASSERT_TRUE(current);
    ASSERT_EQ(1u, current->tracks.size());
    const auto& tr = current->tracks[0];
    EXPECT_NEAR(stamp, current->stamp, 1e-9);
    EXPECT_NEAR(stamp, tr.stamp, 1e-9);
    EXPECT_NEAR(.1 * i, tr.p.x(), .025);
    EXPECT_NEAR(.05, tr.p.y(), .01);
    EXPECT_GT(tr.radius, 0);
    EXPECT_GT(tr.sigma, 0);
    if (i == 0) first = current;
    EXPECT_EQ(first->tracks[0].id, tr.id);
    EXPECT_EQ(first->version + i, current->version);
    if (i == 4) {
      EXPECT_TRUE(tr.moving);
      EXPECT_TRUE(tr.trusted);
      EXPECT_NEAR(1, tr.v.x(), .2);
      EXPECT_NEAR(0, tr.v.y(), .02);
    }
  }
  EXPECT_NEAR(0, first->tracks.front().p.x(), .001);
  EXPECT_DOUBLE_EQ(10, first->tracks.front().stamp);

  for (double t : {10.5, 10.6}) {
    const Vec sensor(-2 + .5 * (t-10), .05);
    advance(t + .01);
    if (t > 10.5) pose(t, sensor);
    // A return in a different direction gives no new observation of this object.
    send(t, sensor, {{-1,2,.5}});
    auto hidden = view();
    ASSERT_TRUE(hidden);
    ASSERT_EQ(1u, hidden->tracks.size());
    EXPECT_NEAR(10.4, hidden->tracks[0].stamp, 1e-9);
    EXPECT_EQ(first->tracks[0].id, hidden->tracks[0].id);
    EXPECT_FALSE(hidden->tracks[0].trusted);
  }
  auto again = replay(10.7, {-1.65,.05}, target(.7));
  ASSERT_TRUE(again);
  ASSERT_EQ(1u, again->tracks.size());
  EXPECT_EQ(first->tracks[0].id, again->tracks[0].id);
  EXPECT_NEAR(10.7, again->tracks[0].stamp, 1e-9);
}

TEST_F(ResearchMap, snapshot_health) {
  // A ray beyond usable range is a healthy scan without an obstacle. A
  // zero-length ROS message conveys no observation.
  advance(12.01);
  pose(11.9, origin);
  pose(12., origin);
  send(12., origin, {{7.05,.05,.6}});
  auto healthy = view();
  ASSERT_TRUE(healthy);
  EXPECT_TRUE(healthy->tracks.empty());
  EXPECT_EQ(0, stateAt(healthy, 2.05));
  advance(12.1);
  const double elapsed = send(12.1, origin, target(1), "missing_sensor");
  EXPECT_LT(elapsed, .020);
  send(12., origin, target(1));
  send(11.9, origin, target(1));
  send(12.1, origin, {});
  ASSERT_TRUE(view());
  EXPECT_EQ(healthy->version, view()->version);
  EXPECT_DOUBLE_EQ(12, view()->stamp);

  auto fresh = replay(12.2, origin, target(2.05));
  ASSERT_TRUE(fresh);
  ASSERT_EQ(1u, fresh->tracks.size());
  EXPECT_EQ(1, stateAt(fresh, 2.05));
  EXPECT_EQ(0, stateAt(healthy, 2.05));
  advance(13.);
  EXPECT_FALSE(view());
  advance(0);
  EXPECT_FALSE(view());
  // The timestamp recurs in a new clock epoch, without new transforms.
  // Reusing a cached world-to-lidar transform would manufacture a scan.
  advance(12.3);
  send(12.2, origin, target(1));
  EXPECT_FALSE(view());
  advance(1.1);
  EXPECT_FALSE(view());
  auto reset = replay(1.2, origin, {{7.05,.05,.6}});
  ASSERT_TRUE(reset);
  EXPECT_GT(reset->version, fresh->version);
  EXPECT_TRUE(reset->tracks.empty());
  EXPECT_EQ(0, stateAt(reset, 2.05));
}

TEST_F(ResearchMap, ray_layers) {
  const Eigen::Vector3d wall(4.05, .05, 1.25);
  // First see the wall from the side to keep the region behind the target unknown.
  auto before = replay(14, {4.05,-1.95}, {wall});
  ASSERT_TRUE(before);
  EXPECT_EQ(1, stateAt(before, 4.05));
  EXPECT_EQ(-1, stateAt(before, 3.05));
  tgh::Snapshot blocked;
  for (int i = 0; i < 3; ++i) {
    // The approach keeps the old x=2.05 hit in shadow on frame three.
    const double x = 2.15 - .1 * i;
    blocked = replay(14.1 + .1*i, origin,
        {wall, {x,.05,.35}, {x+.1,.05,.55}, {x+.2,.05,.8}});
    ASSERT_TRUE(blocked);
    EXPECT_EQ(-1, stateAt(blocked, 3.05));
    EXPECT_EQ(1, stateAt(blocked, 4.05));
  }
  ASSERT_EQ(1u, blocked->tracks.size());
  EXPECT_TRUE(blocked->tracks[0].moving);
  EXPECT_EQ(1, stateAt(blocked, 2.05));
  EXPECT_NE(1, stateAt(blocked, 1.95));
  EXPECT_EQ(1, map->getInflateOccupancy2D(Vec(2.05,.15)));
  EXPECT_NEAR(0, map->getDistance2D(Vec(2.05,.05)), 1e-6);
  for (int i = 0; i < 3; ++i) {
    auto clear = replay(14.4 + .1*i, origin, {wall});
    ASSERT_TRUE(clear);
    EXPECT_EQ(i < 2 ? 1 : 0, stateAt(clear, 2.05));
    EXPECT_EQ(1, stateAt(clear, 4.05));
    EXPECT_EQ(-1, stateAt(clear, 4.55));
  }
  EXPECT_EQ(1, stateAt(blocked, 2.05));
  EXPECT_NE(1, map->getInflateOccupancy2D(Vec(2.05,.15)));
  EXPECT_GT(map->getDistance2D(Vec(2.05,.05)), 1.5);
  EXPECT_NEAR(0, map->getDistance2D(Vec(4.05,.05)), 1e-6);
}

TEST_F(ResearchMap, late_map_subscriptions_do_not_require_a_new_scan) {
  // Exercise the timer on a small map where the diagnostic point lies
  // outside the grid. Request only the region outline at first.
  geometry_msgs::PolygonStamped::ConstPtr outline;
  auto poly_sub = node.subscribe<geometry_msgs::PolygonStamped>("/sdf_map/update_region_poly", 1,
      [&](const geometry_msgs::PolygonStamped::ConstPtr& msg) { outline = msg; });
  auto initial = replay(16, origin, target(2.05));
  ASSERT_TRUE(initial);
  ASSERT_TRUE(displayUntil([&] { return bool(outline); }));
  for (const auto* topic : {"/sdf_map/occupancy_2D", "/sdf_map/occupancy_2D_binary", "/sdf_map/esdf_2D"}) {
    auto publication = ros::TopicManager::instance()->lookupPublication(topic);
    ASSERT_TRUE(publication);
    EXPECT_EQ(0u, publication->getSequence()) << topic;
  }
  nav_msgs::OccupancyGrid::ConstPtr occupancy, binary;
  sensor_msgs::PointCloud2::ConstPtr esdf;
  auto map_sub = node.subscribe<nav_msgs::OccupancyGrid>("/sdf_map/occupancy_2D", 1,
      [&](const nav_msgs::OccupancyGrid::ConstPtr& msg) { occupancy = msg; });
  auto binary_sub = node.subscribe<nav_msgs::OccupancyGrid>("/sdf_map/occupancy_2D_binary", 1,
      [&](const nav_msgs::OccupancyGrid::ConstPtr& msg) { binary = msg; });
  auto esdf_sub = node.subscribe<sensor_msgs::PointCloud2>("/sdf_map/esdf_2D", 1,
      [&](const sensor_msgs::PointCloud2::ConstPtr& msg) { esdf = msg; });
  ASSERT_TRUE(displayUntil([&] { return occupancy && binary && esdf; }));
  const auto& g = initial->grid;
  ASSERT_EQ(g.cells.size(), occupancy->data.size());
  ASSERT_EQ(g.cells.size(), binary->data.size());
  EXPECT_EQ(g.cells.size(), esdf->width * esdf->height);
  EXPECT_DOUBLE_EQ(initial->stamp, occupancy->header.stamp.toSec());
  const int wall = 60 * g.nx + 100;  // cell containing (2.05, .05)
  EXPECT_EQ(-1, occupancy->data[wall]);
  EXPECT_EQ(100, binary->data[wall]);
}

TEST_F(ResearchMap, check_point_signal_works_without_a_map_viewer) {
  // Recreate the map with a different size so (-1.95, 10.1) is in range.
  map.reset();
  node.setParam("sdf_map/map_size_y", 24.);
  map.reset(new SDFMap(node));
  map->initMap();
  node.setParam("sdf_map/map_size_y", 12.);
  int signals = 0;
  auto observer = node.subscribe<std_msgs::Empty>("/sdf_map/check_point_signal", 5,
      [&](const std_msgs::Empty::ConstPtr&) { ++signals; });
  const Vec sensor(-3.95, 10.15);
  ASSERT_TRUE(replay(17., sensor, {{-1.95,10.15,.6}}));
  ASSERT_TRUE(displayUntil([&] { return signals > 0; }));
  advance(ros::Time::now().toSec() + .1);
  callbacks.callAvailable(ros::WallDuration(.002));
  EXPECT_EQ(1, signals);
}
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "test_research_map");
  testing::InitGoogleTest(&argc, argv);
  ros::NodeHandle keep_alive;
  return RUN_ALL_TESTS();
}
