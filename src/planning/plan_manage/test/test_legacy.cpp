#include <gtest/gtest.h>
#include <plan_manage/kino_replan_fsm.h>
#include <ros/callback_queue.h>
#include <cstdlib>
#include <filesystem>
#include <fstream>

namespace {
using Eigen::Vector3d;
using fast_planner::KinoReplanFSM;
using fast_planner::KinodynamicAstar2D;
using fast_planner::NonUniformBspline;
using Path = std::vector<Vector3d>;

TEST(LegacyPrediction, rejects_incomplete_data_then_recovers) {
  ros::NodeHandle nh("~prediction_test");
  nh.setParam("prediction/obj_num",1);
  fast_planner::ObjPredictor predictor(nh);
  predictor.init();
  auto marker=boost::make_shared<visualization_msgs::Marker>();
  marker->scale.x=marker->scale.y=1.;
  for(double z:{0.,-1.,std::numeric_limits<double>::quiet_NaN()}) {
    marker->scale.z=z;
    predictor.markerCallback(marker);
    ASSERT_TRUE(predictor.marker_sub_);
    EXPECT_FALSE(predictor.scale_init_.front());
  }
  marker->scale.z=1.;
  marker->action=visualization_msgs::Marker::DELETE;
  predictor.markerCallback(marker);
  ASSERT_TRUE(predictor.marker_sub_);
  marker->action=visualization_msgs::Marker::ADD;
  predictor.markerCallback(marker);
  ASSERT_TRUE(predictor.scale_init_.front());
  fast_planner::EDTEnvironment field;
  field.setObjPrediction(predictor.getPredictionTraj());
  field.setObjScale(predictor.getObjScale());
  auto& history=predictor.obj_histories_.front()->history_;
  for(double t:{1.,1.,2.}) {
    history.emplace_back(t,0.,0.,t);
    predictor.predictConstVel();
    EXPECT_DOUBLE_EQ(t==2. ? 2.5 : 0.,field.minDistToAllBox(Vector3d::Zero(),3.));
  }
}

// roscpp serializes value publications on its polling thread. Keep input and
// monitor queues separate so checking the notification never re-enters the FSM.
void drain(ros::CallbackQueue& queue) {
  const auto deadline = ros::WallTime::now() + ros::WallDuration(1.0);
  while (ros::WallTime::now() < deadline) {
    if (queue.callOne(ros::WallDuration(0.03)) == ros::CallbackQueue::Empty) return;
  }
  FAIL() << "ROS callback queue did not become idle";
}

struct Attempt {
  bool initial;
  int used_nodes;
  int notifications;
  Vector3d position, velocity, acceleration;
  double yaw;
  Path guide;
  int result;
  bool dynamic;
  double stamp;
};

// Both linker probes delegate to the original implementation. At search
// entry, drain just the subscriber queue to distinguish an early replan
// notification from one emitted after a failed or completed search.
struct Observations {
  ros::CallbackQueue outputs;
  int replans = 0;
  std::vector<Attempt> searches;
  std::vector<nav_msgs::Path> guides;
  std::vector<plan_manage::Bspline> trajectories;
  std::vector<Eigen::VectorXd> retimed_knots;
  bool initially_feasible = true;
};
Observations* observed;

extern "C" int realSearch(KinodynamicAstar2D*, Vector3d, Vector3d, Vector3d, double,
                          Vector3d, Vector3d, double, bool, bool, double, bool)
    asm("__real_" LEGACY_SEARCH);
extern "C" decltype(realSearch) traceSearch asm("__wrap_" LEGACY_SEARCH);
int traceSearch(KinodynamicAstar2D* planner, Vector3d pos, Vector3d vel, Vector3d acc,
                double yaw, Vector3d goal, Vector3d goal_vel, double goal_yaw,
                bool initial, bool dynamic, double stamp, bool generate) {
  drain(observed->outputs);
  Attempt attempt{initial, planner->use_node_num_, observed->replans, pos, vel,
                  acc, yaw, planner->topo_path_, 0, dynamic, stamp};
  attempt.result = realSearch(planner, pos, vel, acc, yaw, goal, goal_vel,
                              goal_yaw, initial, dynamic, stamp, generate);
  observed->searches.push_back(attempt);
  return attempt.result;
}

extern "C" bool realRetime(NonUniformBspline*, bool) asm("__real_" LEGACY_RETIME);
extern "C" decltype(realRetime) traceRetime asm("__wrap_" LEGACY_RETIME);
bool traceRetime(NonUniformBspline* spline, bool show) {
  if (observed->retimed_knots.empty())
    observed->initially_feasible = spline->checkFeasibility(false);
  const bool feasible = realRetime(spline, show);
  observed->retimed_knots.push_back(spline->getKnot());
  return feasible;
}

class Legacy : public testing::Test {
 protected:
  Observations events;
  ros::CallbackQueue inputs;
  ros::NodeHandle nh{"~"};
  ros::Publisher odom, waypoint;
  ros::Subscriber guide_sub, spline_sub, replan_sub;
  KinoReplanFSM fsm;

  virtual bool useSpline() const { return true; }
  virtual bool usePrediction() const { return false; }
  auto& manager() { return *fsm.planner_manager_; }
  auto& map() { return *manager().edt_environment_->sdf_map_; }
  auto& topo() { return *manager().topo_prm_; }
  void SetUp() override {
    observed = &events;
    nh.setCallbackQueue(&inputs);
    nh.setParam("fsm/B_Spline_LocalPlanner", useSpline());
    nh.setParam("search_2D/B_Spline_LocalPlanner", useSpline());
    nh.setParam("manager/dynamic_environment", int(usePrediction()));
    nh.setParam("prediction/obj_num", 1);
    fsm.init(nh);
    manager().local_data_.duration_ = 0.0;
    // Use one deterministic timer tick per step. The original subscribers,
    // planner modules and publishers remain connected on the rostest master.
    fsm.exec_timer_.stop();
    fsm.safety_timer_.stop();
    fsm.odom_record_timer_.stop();
    fsm.topo_update_timer_.stop();
    map().vis_timer_.stop();
    map().occ_timer_.stop();
    map().voronoi_layer_->voronoi_update_timer_.stop();
    auto& occupancy = map().md_.occupancy_buffer_inflate_2D_;
    std::fill(occupancy.begin(), occupancy.end(), 0);
    const auto& size = map().mp_.map_voxel_num_;
    map().voronoi_layer_->update_by_occupancy_map(occupancy, size.x(), size.y());
    fillDistance(1.0);

    odom = nh.advertise<nav_msgs::Odometry>("/odom_world", 1);
    waypoint = nh.advertise<nav_msgs::Path>("/waypoint_generator/waypoints", 1);
    ros::NodeHandle monitor;
    monitor.setCallbackQueue(&events.outputs);
    guide_sub = monitor.subscribe<nav_msgs::Path>("/TopoPlan/guide_path", 10,
        [this](const nav_msgs::PathConstPtr& msg) { events.guides.push_back(*msg); });
    replan_sub = monitor.subscribe<std_msgs::Empty>("/planning/replan", 10,
        [this](const std_msgs::EmptyConstPtr&) { ++events.replans; });
    spline_sub = monitor.subscribe<plan_manage::Bspline>("/planning/bspline", 10,
        [this](const plan_manage::BsplineConstPtr& msg) { events.trajectories.push_back(*msg); });
    ASSERT_TRUE(odom.getNumSubscribers() && waypoint.getNumSubscribers());
    ASSERT_TRUE(guide_sub.getNumPublishers() && replan_sub.getNumPublishers()
                && spline_sub.getNumPublishers());
  }

  void fillDistance(double d) {
    auto& grid = map().md_.distance_buffer_all_2D_;
    std::fill(grid.begin(), grid.end(), d);
  }

  void setDistance(double x, double y, double d) {
    Eigen::Vector2i cell;
    map().posToIndex2D(Eigen::Vector2d(x, y), cell);
    map().md_.distance_buffer_all_2D_.at(map().toAddress2D(cell)) = d;
  }

  void sendOdometry(double x, double y, double vx, double vy, double yaw) {
    nav_msgs::Odometry msg;
    msg.pose.pose.position.x = x;
    msg.pose.pose.position.y = y;
    msg.pose.pose.orientation = tf::createQuaternionMsgFromYaw(yaw);
    msg.twist.twist.linear.x = vx;
    msg.twist.twist.linear.y = vy;
    odom.publish(msg);
    drain(inputs);
  }

  void runTimer(ros::Timer& timer) {
    timer.start();
    const auto result = inputs.callOne(ros::WallDuration(1.0));
    timer.stop();
    ASSERT_EQ(ros::CallbackQueue::Called, result);
    drain(events.outputs);
  }

  void tick() { runTimer(fsm.exec_timer_); }

  void sendGoal() {
    nav_msgs::Path goal;
    goal.poses.resize(1);
    goal.poses[0].pose.position.x = 5.05;
    goal.poses[0].pose.position.y = 0.05;
    goal.poses[0].pose.orientation.w = 1;
    waypoint.publish(goal);
    drain(inputs);
  }

  void enterGeneration() {
    sendOdometry(0.05, 0.05, 0.6, 0, 0);
    sendGoal();
    tick();
    tick();
    ASSERT_EQ(KinoReplanFSM::GEN_NEW_TRAJ, fsm.exec_state_);
  }

  // Uniform cubic with x(t) = 0.05 + t + j*(t^3 + t)/6 and x''(t) = j*t.
  void executing(double jerk = 0) {
    Eigen::MatrixXd points(11, 3);
    for (int i = 0; i < points.rows(); ++i) {
      double t = i - 1;
      points.row(i) << 0.05 + t + jerk * t * t * t / 6, 0.05, 0.0;
    }
    auto& info = manager().local_data_;
    info.position_traj_.setUniformBspline(points, 3, 1.0);
    info.velocity_traj_ = info.position_traj_.getDerivative();
    info.acceleration_traj_ = info.velocity_traj_.getDerivative();
    info.duration_ = 8.0;
    info.start_time_ = ros::Time::now();
    info.start_pos_ = info.position_traj_.evaluateDeBoorT(0);
    fsm.exec_state_ = KinoReplanFSM::EXEC_TRAJ;
    fsm.last_plan_time_ = 0.0;
  }
};

class LegacyCMU : public Legacy {
  bool useSpline() const override { return false; }
};

class LegacyDynamic : public Legacy {
  bool usePrediction() const override { return true; }
};

TEST_F(LegacyDynamic, transient_obstacle_before_departure_does_not_replace_goal) {
  ASSERT_NO_FATAL_FAILURE(enterGeneration());
  auto& predictor = *manager().obj_predictor_;
  predictor.predict_timer_.stop();
  auto& box = predictor.getPredictionTraj()->front();
  box.polys.resize(3, Eigen::Matrix<double, 6, 1>::Zero());
  predictor.getObjScale()->front() = Vector3d(.4, .4, 4.);
  const auto goal = fsm.end_pt_;
  const auto now = (ros::Time::now() - fast_planner::ObjHistory::global_start_time_).toSec();
  box.polys[0](0) = goal.x();
  box.polys[1](0) = goal.y() - now;
  box.polys[1](1) = 1.;
  runTimer(fsm.safety_timer_);
  ASSERT_EQ(goal, fsm.end_pt_);
  tick();
  EXPECT_EQ(KinoReplanFSM::EXEC_TRAJ, fsm.exec_state_);
  ASSERT_FALSE(events.searches.empty());
  EXPECT_EQ(KinodynamicAstar2D::REACH_END, events.searches.back().result);
}

TEST_F(LegacyDynamic, predictor_clock_applies_to_both_attempts_and_monitoring) {
  ASSERT_NO_FATAL_FAILURE(enterGeneration());
  auto& predictor = *manager().obj_predictor_;
  predictor.predict_timer_.stop();
  auto& box = predictor.getPredictionTraj()->front();
  box.polys.resize(3, Eigen::Matrix<double, 6, 1>::Zero());
  predictor.getObjScale()->front() = Vector3d(.4, .4, 4.);
  // The predicted box is on the start pose. The safety callback has
  // never run, so the manager itself must already share the predictor.
  box.polys[0](0) = .05;
  box.polys[1](0) = .05;
  tick();
  ASSERT_EQ(2u, events.searches.size());
  EXPECT_TRUE(events.trajectories.empty());
  const auto origin = fast_planner::ObjHistory::global_start_time_;
  for (const auto& attempt : events.searches) {
    EXPECT_TRUE(attempt.dynamic);
    EXPECT_DOUBLE_EQ((manager().local_data_.start_time_ - origin).toSec(), attempt.stamp);
    EXPECT_EQ(KinodynamicAstar2D::NO_PATH, attempt.result);
  }
  // At the next attempt it is far away, but at prediction time zero
  // it would still occupy the start.
  box.polys[1](1) = 1.;
  tick();
  ASSERT_EQ(1u, events.trajectories.size());
  ASSERT_EQ(KinoReplanFSM::EXEC_TRAJ, fsm.exec_state_);
  executing();
  auto& info = manager().local_data_;
  const double end = (info.start_time_ - origin).toSec() + info.duration_;
  box.polys[0](0) = 5.05;
  box.polys[1](0) = .05 - end;
  runTimer(fsm.safety_timer_);
  EXPECT_EQ(KinoReplanFSM::REPLAN_TRAJ, fsm.exec_state_);
  EXPECT_GT((fsm.end_pt_.head<2>() - Eigen::Vector2d(5.05, .05)).norm(), .4);
  // On the synthetic trajectory x = .05 + t, the box crosses at t = 2.
  box.polys[0](0) = 2.05;
  box.polys[1](0) += 6.;
  double distance = 0.;
  EXPECT_FALSE(manager().checkTrajCollision(distance));
  EXPECT_GT(distance, 1.);
  EXPECT_LT(distance, 2.);
}

TEST_F(Legacy, grid_reinitialization_drops_old_paths_and_reuses_nodes) {
  auto& grid=*topo().astar2D_path_finder_;
  const Vector3d start(.05,.05,0.), goal(1.05,.05,0.);
  grid.init();
  ASSERT_EQ(grid.REACH_END,grid.search(start,goal,.2));
  ASSERT_FALSE(grid.getVisitedNodes().empty());
  const auto* first=grid.getVisitedNodes().front();
  grid.init();
  EXPECT_TRUE(grid.getPath().empty());
  EXPECT_TRUE(grid.getVisitedNodes().empty());
  ASSERT_EQ(grid.REACH_END,grid.search(start,goal,.2));
  ASSERT_FALSE(grid.getVisitedNodes().empty());
  EXPECT_EQ(first,grid.getVisitedNodes().front());
}

TEST_F(Legacy, legacy_best) {
  // A small detour starts sideways and costs 0.1 m less in distance.
  // The forward alternative wins on combined length and initial heading.
  const Path sideways{{0, 0, 0}, {0, 0.2, 0}, {4, 0, 0}};
  const Path forward{{0, 0, 0}, {1, 0, 0}, {2.5, 0.7, 0}, {4, 0, 0}};
  topo().path_container_front_.emplace_back(sideways, topo().pathLength(sideways));
  topo().path_container_front_.emplace_back(forward, topo().pathLength(forward));
  Path sparse;
  const auto dense = topo().findGuidePath(Vector3d::Zero(), sparse);
  drain(events.outputs);
  ASSERT_EQ(forward, sparse);
  ASSERT_GT(dense.size(), sparse.size());
  EXPECT_EQ(forward.front(), dense.front());
  EXPECT_EQ(forward.back(), dense.back());
  for (size_t i = 1; i < dense.size(); ++i)
    EXPECT_LE((dense[i] - dense[i - 1]).norm(), 0.100001);
  ASSERT_EQ(1u, events.guides.size());
  const auto& msg = events.guides.front();
  EXPECT_EQ("world", msg.header.frame_id);
  ASSERT_EQ(forward.size(), msg.poses.size());
  for (size_t i = 0; i < forward.size(); ++i) {
    EXPECT_DOUBLE_EQ(forward[i].x(), msg.poses[i].pose.position.x);
    EXPECT_DOUBLE_EQ(forward[i].y(), msg.poses[i].pose.position.y);
  }
}

TEST_F(Legacy, legacy_empty) {
  Path sparse{Vector3d::Zero()};
  EXPECT_TRUE(topo().findGuidePath(Vector3d::Zero(), sparse).empty());
  ASSERT_TRUE(sparse.empty());
  const Path back{{0, 0, 0}, {-1, 0, 0}};
  topo().path_container_back_.emplace_back(back, 1.);
  EXPECT_TRUE(topo().findGuidePath(Vector3d::Zero(), sparse).empty());
  topo().path_container_front_.emplace_back(Path{Vector3d::Zero()}, 0.);
  topo().path_container_front_.emplace_back(Path(2, Vector3d::Zero()), 0.);
  EXPECT_TRUE(topo().findGuidePath(Vector3d::Zero(), sparse).empty());
  EXPECT_TRUE(sparse.empty());
  drain(events.outputs);
  EXPECT_TRUE(events.guides.empty());
}

TEST_F(Legacy, degenerate_candidates_cannot_displace_a_valid_guide) {
  const Vector3d start(.05, .05, 0), end(2.05, .05, 0);
  topo().path_container_front_.emplace_back(Path{start}, 0.);
  topo().path_container_back_.emplace_back(Path{start, start}, 0.);
  topo().checkPathContainerObstacle();
  ASSERT_FALSE(topo().path_container_front_.front().safty);
  ASSERT_FALSE(topo().path_container_back_.front().safty);
  topo().path_container_front_.emplace_back(Path{start, start, end}, 2.);
  topo().start_change_ = {start};
  topo().preprocess();
  Path sparse;
  ASSERT_FALSE(topo().findGuidePath(Vector3d::Zero(), sparse).empty());
  EXPECT_TRUE(start.isApprox(sparse.front(), 1e-12));
  EXPECT_TRUE(end.isApprox(sparse.back(), 1e-12));
}

TEST_F(Legacy, already_at_goal_requires_no_zero_duration_spline) {
  sendOdometry(5.05, .05, 0., 0., 0.);
  sendGoal();
  tick();
  tick();
  tick();
  EXPECT_EQ(KinoReplanFSM::WAIT_TARGET, fsm.exec_state_);
  EXPECT_FALSE(fsm.have_target_);
  EXPECT_TRUE(events.trajectories.empty());
}

TEST_F(Legacy, invalid_waypoint_preserves_target) {
  sendGoal();
  const Vector3d target = fsm.end_pt_;
  nav_msgs::Path rejected;
  rejected.poses.resize(1);
  rejected.poses[0].pose.orientation.w = 1.;
  for (double z : {-0.11, std::numeric_limits<double>::quiet_NaN()}) {
    rejected.poses[0].pose.position.z = z;
    waypoint.publish(rejected);
    drain(inputs);
    ASSERT_EQ(target, fsm.end_pt_);
  }
  waypoint.publish(nav_msgs::Path());
  drain(inputs);
  EXPECT_EQ(target, fsm.end_pt_);
  EXPECT_TRUE(fsm.have_target_);
}

TEST_F(Legacy, legacy_cache) {
  fillDistance(0.1);  // Stop in search so no successful trajectory can mask reuse.
  Path history;
  Vector3d target(4, 0, 0);
  auto attempt = [&] {
    return manager().kinodynamicReplan({0, 0, 0}, {0.5, 0, 0}, Vector3d::Zero(),
        target, Vector3d::Zero(), Vector3d::Zero(), Vector3d::Zero(), history);
  };
  const Path prior{{0, 0, 0}, {2, 1, 0}, {4, 0, 0}};
  manager().plan_data_.topo_guide_path_ = prior;
  ASSERT_FALSE(attempt());
  events.searches.clear();
  // The search object may retain an earlier guide on reset. Clear it to
  // verify that this call forwards the manager's cached guide again.
  manager().kino_path_finder_->setGuidePath({});
  manager().plan_data_.topo_guide_path_.clear();
  ASSERT_FALSE(attempt());
  ASSERT_FALSE(events.searches.empty());
  EXPECT_EQ(prior, events.searches.front().guide);
  manager().plan_data_.topo_guide_path_ = prior;
  sendGoal();
  EXPECT_TRUE(manager().plan_data_.topo_guide_path_.empty());
  EXPECT_TRUE(manager().kino_path_finder_->topo_path_.empty());
  events.searches.clear();
  target = fsm.end_pt_;
  ASSERT_FALSE(attempt());
  ASSERT_FALSE(events.searches.empty());
  EXPECT_TRUE(events.searches.front().guide.empty());
  drain(events.outputs);
  EXPECT_TRUE(events.guides.empty());
}

TEST_F(LegacyCMU, legacy_cmu) {
  ASSERT_NO_FATAL_FAILURE(enterGeneration());
  tick();
  ASSERT_EQ(KinoReplanFSM::EXEC_TRAJ, fsm.exec_state_);
  ASSERT_EQ(1u, events.guides.size());
  EXPECT_FALSE(events.guides.front().poses.empty());
  EXPECT_TRUE(events.searches.empty());
  EXPECT_TRUE(events.trajectories.empty());
  tick();
  EXPECT_EQ(KinoReplanFSM::REPLAN_TRAJ, fsm.exec_state_);
  EXPECT_TRUE(events.trajectories.empty());
}

TEST_F(Legacy, legacy_tgh) {
  ASSERT_NO_FATAL_FAILURE(enterGeneration());
  executing(0.37);
  const auto start = ros::Time::now() - ros::Duration(1.0);
  manager().local_data_.start_time_ = start;
  sendOdometry(0.55, 0.15, 0.45, -0.08, -0.17);
  // A new waypoint during execution requests replanning through the real subscriber.
  sendGoal();
  ASSERT_EQ(KinoReplanFSM::REPLAN_TRAJ, fsm.exec_state_);
  ASSERT_EQ(0, events.replans);
  const double t_before = (ros::Time::now() - start).toSec();
  tick();
  ASSERT_FALSE(events.searches.empty());
  const auto& first = events.searches.front();
  EXPECT_EQ(1, first.notifications);
  EXPECT_EQ(1, events.replans);
  EXPECT_TRUE(first.position.isApprox(Vector3d(0.55, 0.15, 0)));
  EXPECT_TRUE(first.velocity.isApprox(Vector3d(0.45, -0.08, 0)));
  const double t_after = (manager().local_data_.start_time_ - start).toSec();
  EXPECT_GE(first.acceleration.x(), 0.37 * t_before - 1e-9);
  EXPECT_LE(first.acceleration.x(), 0.37 * t_after + 1e-9);
  EXPECT_NEAR(0, first.acceleration.y(), 1e-9);
  EXPECT_NEAR(-0.17, first.yaw, 1e-12);
  ASSERT_EQ(1u, events.guides.size());
  ASSERT_EQ(1u, events.trajectories.size());
  EXPECT_EQ(KinoReplanFSM::EXEC_TRAJ, fsm.exec_state_);
  const auto& msg = events.trajectories.front();
  ASSERT_EQ(3, msg.order);
  ASSERT_GT(msg.knots.size(), 7u);
  const double duration = msg.knots[msg.knots.size() - 4] - msg.knots[3];
  EXPECT_GT(duration, 0);
  ASSERT_GT(msg.yaw_pts.size(), 3u);
  EXPECT_NEAR(duration, msg.yaw_dt * (msg.yaw_pts.size() - 3), 1e-8);
}

TEST_F(Legacy, short_shot_and_triangular_braking) {
  auto& planner = *manager().kino_path_finder_;
  const Vector3d start(.05, .05, 0);
  for (const double length : {.001, .25}) {
    const Vector3d goal = start + length * Vector3d::UnitX();
    planner.reset();
    ASSERT_EQ(planner.REACH_END, planner.search(start, Vector3d::Zero(), Vector3d::Zero(), 0,
                                               goal, Vector3d::Zero(), 0, false));
    double step = .1;
    const auto path = planner.getKinoTraj(step);
    ASSERT_GE(path.size(), 2u);
    EXPECT_NEAR((path.size() - 1) * step, 2. * std::sqrt(length), 1e-9);
    EXPECT_NEAR(path.back().x(), goal.x(), 1e-10);
    double invalid = -.01;
    EXPECT_TRUE(planner.getKinoTraj(invalid).empty());
  }
}

TEST_F(Legacy, sample_can_cross_several_primitives) {
  auto& planner = *manager().kino_path_finder_;
  planner.max_tau_ = .1;
  planner.shot_distance_ = .6;
  ASSERT_EQ(planner.REACH_END, planner.search({.05, .05, 0}, Vector3d::UnitX(), Vector3d::Zero(), 0,
                                             {2.05, .05, 0}, Vector3d::Zero(), 0, false));
  double step = .5;
  const auto path = planner.getKinoTraj(step);
  ASSERT_GE(path.size(), 3u);
  EXPECT_NEAR(path[1].x(), .55, 1e-9);
  EXPECT_NEAR(path[2].x(), 1.05, 1e-9);
  EXPECT_NEAR(path.back().x(), 2.05, 1e-9);
}

TEST_F(Legacy, kino_horizon_keeps_initial_acceleration_and_terminal_velocity) {
  auto& planner = *manager().kino_path_finder_;
  planner.horizon_ = 1.;
  planner.shot_distance_ = .2;
  const Vector3d start(.05, .05, 0), goal(6.05, .05, 0);
  planner.setGuidePath({start, goal});
  ASSERT_EQ(planner.REACH_HORIZON, planner.search(start, {.4, 0, 0}, {.3, 0, 0}, 0,
                                                 goal, Vector3d::Zero(), 0, true));
  double dt = .01;
  const auto samples = planner.getKinoTraj(dt);
  ASSERT_GT(samples.size(), 4u);
  EXPECT_NEAR(samples[1].x(), .05 + .4*dt + .15*dt*dt, 1e-9);
  Path derivatives;
  planner.getDerivatives(derivatives);
  ASSERT_EQ(4u, derivatives.size());
  EXPECT_NEAR(derivatives[2].x(), .3, 1e-9);
  EXPECT_NEAR(derivatives[1].x(), (samples.back().x()-samples[samples.size()-2].x())/dt, dt);
  EXPECT_GT(derivatives[1].norm(), .3);
}

TEST_F(Legacy, expired_horizon_keeps_the_goal_until_a_final_trajectory) {
  ASSERT_NO_FATAL_FAILURE(enterGeneration());
  auto& planner = *manager().kino_path_finder_;
  auto& info = manager().local_data_;
  planner.horizon_ = 1.;
  planner.shot_distance_ = .2;
  fsm.end_yaw_.x() = .9;
  tick();
  ASSERT_EQ(KinoReplanFSM::EXEC_TRAJ, fsm.exec_state_);
  ASSERT_EQ(KinodynamicAstar2D::REACH_HORIZON, events.searches.back().result);
  const auto tangent = info.velocity_traj_.evaluateDeBoorT(info.duration_);
  ASSERT_GT(tangent.head<2>().norm(), .1);
  EXPECT_NEAR(std::atan2(tangent.y(), tangent.x()), info.yaw_traj_.evaluateDeBoorT(info.duration_)[0], 1e-6);
  info.start_time_ = ros::Time::now() - ros::Duration(info.duration_ + .1);
  tick();
  ASSERT_TRUE(fsm.have_target_);
  ASSERT_EQ(KinoReplanFSM::GEN_NEW_TRAJ, fsm.exec_state_);
  planner.horizon_ = 7.;
  planner.shot_distance_ = 6.;
  fsm.end_yaw_.setZero();
  tick();
  ASSERT_EQ(KinoReplanFSM::EXEC_TRAJ, fsm.exec_state_);
  ASSERT_EQ(KinodynamicAstar2D::REACH_END, events.searches.back().result);
  info.start_time_ = ros::Time::now() - ros::Duration(info.duration_ + .1);
  tick();
  EXPECT_FALSE(fsm.have_target_);
  EXPECT_EQ(KinoReplanFSM::WAIT_TARGET, fsm.exec_state_);
}

// Exercise the same map, initialization and search entry point as the FSM.
TEST_F(Legacy, kino_expands_acceleration_from_rest_and_preserves_time) {
  auto& planner = *manager().kino_path_finder_;
  planner.show_search_tree_ = false;
  planner.shot_distance_ = .6;
  const Vector3d start(.05, .05, 0), goal(2.05, .05, 0);
  planner.setGuidePath({start, {1.05, .05, 0}, goal});
  ASSERT_EQ(planner.REACH_END, planner.search(start, Vector3d::Zero(), Vector3d::Zero(), 0,
                                             goal, {.4, 0, 0}, 0, false));
  const auto nodes = planner.getVisitedNodes();
  ASSERT_GT(nodes.size(), 2u);
  bool speed_only = false;
  for (const auto* n : nodes) {
    if (!n->parent) continue;
    const auto& prev = n->parent->state;
    const double v = n->state(3);
    ASSERT_NEAR(v, prev(3) + n->input(0) * n->duration, 1e-9);
    ASSERT_NEAR(n->time, n->parent->time + n->duration, 1e-9);
    ASSERT_GE(v, -1e-10);
    ASSERT_LE(v, 1. + 1e-10);
    const double peak = std::max(v, prev(3));
    ASSERT_LE(std::hypot(n->input(0), peak * peak * std::tan(n->input(1)) / .7), 1. + 1e-9);
    if (n->index == n->parent->index && std::abs(v - prev(3)) > .05) speed_only = true;
  }
  EXPECT_TRUE(speed_only);
  EXPECT_TRUE(planner.getSearchTree().empty());
  double dt = .031;
  const auto samples = planner.getKinoTraj(dt);
  ASSERT_GT(samples.size(), 3u);
  EXPECT_TRUE(samples.front().isApprox(start));
  EXPECT_LT((samples.back() - goal).norm(), 1e-8);
  EXPECT_LE((samples[1] - samples[0]).norm(), .5 * dt * dt + 1e-9);
  for (size_t i = 2; i < samples.size(); ++i) {
    ASSERT_LE((samples[i] - samples[i-1]).norm(), dt + 1e-9);
    ASSERT_LE((samples[i] - 2*samples[i-1] + samples[i-2]).norm(), dt * dt + 1e-9);
  }
  double ts = .17;
  Path sparse, derivatives;
  planner.getSamples(ts, sparse, derivatives);
  ASSERT_GE(sparse.size(), 2u);
  EXPECT_NEAR(ts * (sparse.size()-1), dt * (samples.size()-1), 1e-9);
  ASSERT_EQ(4u, derivatives.size());
  EXPECT_TRUE(derivatives[0].isZero(1e-9));
  EXPECT_NEAR(derivatives[1].x(), .4, 1e-9);
  EXPECT_LE(derivatives[2].norm(), 1. + 1e-9);
  EXPECT_LE(derivatives[3].norm(), 1. + 1e-9);
}

TEST_F(Legacy, kino_rejects_infeasible_braking_and_invalid_boundary_states) {
  auto& planner = *manager().kino_path_finder_;
  auto attempt = [&](double distance, double v0, double vf) {
    planner.reset();
    return planner.search({.05, .05, 0}, {v0, 0, 0}, Vector3d::Zero(), 0,
                          {.05+distance, .05, 0}, {vf, 0, 0}, 0, false);
  };
  // At 1 m/s braking with at most 1 m/s² takes at least 0.5 m.
  EXPECT_EQ(planner.REACH_END, attempt(.5, 1., 0.));
  EXPECT_EQ(planner.NO_PATH, attempt(.3, 1., 0.));
  double dt = .1;
  EXPECT_TRUE(planner.getKinoTraj(dt).empty());
  EXPECT_EQ(planner.NO_PATH, attempt(.3, 0., 1.));
  EXPECT_EQ(planner.NO_PATH, attempt(2., 1.01, 0.));
  EXPECT_EQ(planner.NO_PATH, attempt(2., 0., 1.01));
  EXPECT_EQ(planner.NO_PATH, attempt(2., -.5, 0.));
  setDistance(.85, .05, .1);
  EXPECT_EQ(planner.NO_PATH, attempt(.8, 0., 0.));
}

TEST_F(Legacy, kino_turn_limits_total_acceleration_and_hits_pose) {
  auto& planner = *manager().kino_path_finder_;
  const Vector3d goal(2.05, 2.05, 0);
  ASSERT_EQ(planner.REACH_END, planner.search({.05, .05, 0}, Vector3d::Zero(), Vector3d::Zero(), 0,
                                             goal, {0, .3, 0}, M_PI_2, false));
  double dt = .013;
  const auto samples = planner.getKinoTraj(dt);
  ASSERT_GT(samples.size(), 10u);
  EXPECT_LT((samples.back() - goal).norm(), 1e-8);
  for (size_t i = 2; i < samples.size(); ++i) {
    ASSERT_LE((samples[i] - 2*samples[i-1] + samples[i-2]).norm(), dt*dt + 1e-9);
  }
  Path derivatives;
  planner.getDerivatives(derivatives);
  ASSERT_EQ(4u, derivatives.size());
  EXPECT_LT((derivatives[1] - Vector3d(0, .3, 0)).norm(), 1e-8);
}

TEST_F(Legacy, kino_dynamic_checks_use_the_requested_clock) {
  auto& planner = *manager().kino_path_finder_;
  auto prediction = std::make_shared<std::vector<fast_planner::PolynomialPrediction>>(1);
  auto& box = prediction->front();
  box.polys.resize(3, Eigen::Matrix<double, 6, 1>::Zero());
  box.polys[0](0) = .05;
  box.polys[1](0) = .05;
  box.polys[1](1) = 1.;
  manager().edt_environment_->setObjPrediction(prediction);
  manager().edt_environment_->setObjScale(std::make_shared<Path>(1, Vector3d(.2, .2, .2)));
  auto attempt = [&](double stamp) {
    planner.reset();
    return planner.search({.05, .05, 0}, Vector3d::Zero(), Vector3d::Zero(), 0,
                          {.85, .05, 0}, Vector3d::Zero(), 0, false, true, stamp);
  };
  EXPECT_EQ(planner.NO_PATH, attempt(-1.));
  EXPECT_EQ(planner.REACH_END, attempt(2.));
}

TEST_F(Legacy, kino_low_speed_initial_motion_and_short_stops) {
  auto& planner = *manager().kino_path_finder_;
  const Vector3d start(.05, .05, 0);
  auto approach = [&](double v, double distance) {
    return planner.search(start, {v, 0, 0}, Vector3d::Zero(), 0,
                          {.05+distance, .05, 0}, Vector3d::Zero(), 0, true);
  };
  // The initial 0.02 m of coasting stays in the start cell.
  EXPECT_EQ(planner.REACH_END, approach(.1, 1.));
  EXPECT_EQ(planner.NO_PATH, approach(1., .1));
  EXPECT_EQ(planner.REACH_END, approach(0., 0.));
  double dt = .1;
  const auto path = planner.getKinoTraj(dt);
  ASSERT_EQ(1u, path.size());
  EXPECT_EQ(start, path.front());
}

TEST_F(Legacy, kino_can_brake_before_a_close_turn) {
  auto& planner = *manager().kino_path_finder_;
  // At 1 m/s the minimum-radius turn exceeds the acceleration limit.
  // There is space to brake on a straight prefix before the turn.
  const Vector3d goal(.45 + std::sin(.5), .05 + 1. - std::cos(.5), 0);
  ASSERT_EQ(planner.REACH_END, planner.search({.05, .05, 0}, Vector3d::UnitX(),
      Vector3d::Zero(), 0, goal, Vector3d::Zero(), .5, false));
  double dt = .02;
  const auto path = planner.getKinoTraj(dt);
  ASSERT_GE(path.size(), 3u);
  // Coasting initially is allowed. Slow down before leaving the straight
  // section and avoid a longer Dubins loop after passing the turning point.
  double length = 0.;
  bool braked_before_turn = false;
  for (size_t i = 1; i < path.size(); ++i) {
    const double ds = (path[i] - path[i-1]).norm();
    length += ds;
    if (std::abs(path[i].y() - .05) < 1e-8 && ds/dt < .95) braked_before_turn = true;
    if (i >= 2) {
      ASSERT_LE((path[i] - 2*path[i-1] + path[i-2]).norm(), dt*dt + 1e-9);
    }
  }
  EXPECT_TRUE(braked_before_turn);
  EXPECT_LT(length, 1.);
  EXPECT_LT((path.back()-goal).norm(), 1e-7);
}

TEST_F(Legacy, kino_reverse_keeps_signed_velocities) {
  auto& planner = *manager().kino_path_finder_;
  planner.reverse_enable_ = true;
  planner.shot_distance_ = .8;
  const Vector3d goal(-1.95, .05, 0);
  ASSERT_EQ(planner.REACH_END, planner.search({.05, .05, 0}, {-.3, 0, 0},
      Vector3d::Zero(), 0, goal, {-.2, 0, 0}, 0, false));
  Path path, derivatives;
  double dt = .03;
  planner.getSamples(dt, path, derivatives);
  ASSERT_GE(path.size(), 3u);
  ASSERT_EQ(4u, derivatives.size());
  EXPECT_NEAR(derivatives[0].x(), -.3, 1e-9);
  EXPECT_NEAR(derivatives[1].x(), -.2, 1e-9);
  EXPECT_NEAR(path.back().x(), goal.x(), 1e-8);
  for (size_t i=1; i<path.size(); ++i) EXPECT_LE(path[i].x(), path[i-1].x());
}

TEST_F(Legacy, kino_slow_reversal_requires_a_stopped_node) {
  auto& planner = *manager().kino_path_finder_;
  planner.reverse_enable_ = true;
  KinodynamicAstar2D::State start;
  start << .05, .05, 0., 1e-5, 0., 0.;
  EXPECT_TRUE(planner.feasible({start, -5e-5, 0., .2}, 0.));
  EXPECT_FALSE(planner.feasible({start, -1e-4, 0., .2}, 0.));
}

TEST_F(Legacy, kino_full_pool_still_checks_queued_connections) {
  auto& planner = *manager().kino_path_finder_;
  planner.allocate_num_ = 3;
  planner.acc_discrete_num_ = 1;
  planner.lambda_heu_ = 0.;
  planner.shot_distance_ = .78;
  // The .2 s successor is popped first. Only the .4 s successor is close
  // enough to connect, and both have already been allocated.
  EXPECT_EQ(planner.REACH_END, planner.search({.05, .05, 0}, Vector3d::Zero(), Vector3d::Zero(),
                                            0., {.90, .05, 0}, Vector3d::Zero(), 0., false));
  EXPECT_EQ(3, planner.use_node_num_);
}

TEST_F(Legacy, kino_only_replaces_open_edge_after_checking_its_endpoint) {
  auto& planner = *manager().kino_path_finder_;
  planner.allocate_num_ = 2;
  planner.acc_discrete_num_ = 1;
  planner.resolution_ = planner.vel_resolution_ = 1.;
  planner.horizon_ = .18;
  planner.shot_distance_ = 0.;
  // Both 0.4 s motions share a search key. Braking ends at x=.03.
  // Coasting costs less but only its last sample enters the x=[.1,.2) map cell.
  for (bool blocked : {true, false}) {
    setDistance(.15, .05, blocked ? .1 : 1.);
    ASSERT_EQ(planner.REACH_HORIZON, planner.search({-.17, .05, 0}, {.7, 0, 0},
        Vector3d::Zero(), 0., {1.05, .05, 0}, Vector3d::Zero(), 0., false));
    double dt = .1;
    const auto path = planner.getKinoTraj(dt);
    ASSERT_FALSE(path.empty());
    EXPECT_NEAR(path.back().x(), blocked ? .03 : .11, 1e-9);
  }
}

TEST_F(Legacy, kino_crossing_obstacle_changes_arrival_time) {
  auto& planner = *manager().kino_path_finder_;
  auto prediction = std::make_shared<std::vector<fast_planner::PolynomialPrediction>>(1);
  auto& box = prediction->front();
  box.polys.resize(3, Eigen::Matrix<double, 6, 1>::Zero());
  box.polys[0](0) = .55;
  box.polys[1](0) = -2.95;
  box.polys[1](1) = 3.;
  manager().edt_environment_->setObjPrediction(prediction);
  manager().edt_environment_->setObjScale(std::make_shared<Path>(1, Vector3d(.1, .4, .2)));
  const Vector3d start(.05, .05, 0), goal(1.05, .05, 0);
  // Earliest arrival would cross x=.55 at t=1, exactly as the box passes.
  ASSERT_EQ(planner.REACH_END, planner.search(start, Vector3d::Zero(), Vector3d::Zero(), 0,
                                             goal, Vector3d::Zero(), 0, false, true, 0.));
  double dt = .01;
  auto path = planner.getKinoTraj(dt);
  ASSERT_GT(path.size(), 2u);
  EXPECT_GT((path.size()-1)*dt, 2.01);
  for (size_t i=0; i<path.size(); ++i)
    ASSERT_GE(manager().edt_environment_->evaluateCoarseEDT(path[i], i*dt, true), .2 - 1e-8);
}

TEST_F(Legacy, kino_steers_around_blocked_direct_connection) {
  auto& planner = *manager().kino_path_finder_;
  const Vector3d start(.05, .05, 0), goal(4.05, .05, 0);
  // The straight connector crosses a blocked rectangle. Use the same
  // control discretization and steering costs as the vehicle launch.
  planner.acc_discrete_num_ = 2;
  planner.steering_penalty_ = planner.steering_change_penalty_ = 1.;
  planner.setGuidePath({start, {1.75, .8, 0}, {2.35, .8, 0}, goal});
  for (double x : {1.95, 2.05, 2.15})
    for (double y : {-.15, -.05, .05, .15, .25}) setDistance(x, y, .1);
  ASSERT_EQ(planner.REACH_END, planner.search(start, Vector3d::Zero(), Vector3d::Zero(), 0,
                                             goal, Vector3d::Zero(), 0, true));
  double dt = .01;
  const auto path = planner.getKinoTraj(dt);
  ASSERT_GT(path.size(), 2u);
  EXPECT_FALSE(planner.getSearchTree().empty());
  EXPECT_LT((path.back()-goal).norm(), 1e-7);
  for (size_t i=2; i<path.size(); ++i) {
    ASSERT_GE(map().getDistance2D(path[i]), .2);
    ASSERT_LE((path[i]-2*path[i-1]+path[i-2]).norm(), dt*dt+1e-9);
  }
}

TEST_F(Legacy, legacy_clearance) {
  auto& search = *manager().kino_path_finder_;
  auto run = [&](bool initial) {
    search.reset();
    return search.search({0.05, 0.05, 0}, {0.6, 0, 0}, Vector3d::Zero(), 0,
                         {0.85, 0.05, 0}, Vector3d::Zero(), 0, initial);
  };
  // Inside the near-goal cell, a rejected shot has no fallback motion.
  // Initial search must first extend straight for 0.2 s before shooting.
  for (bool initial : {true, false}) {
    SCOPED_TRACE(initial);
    setDistance(0.15, 0.05, 0.1);
    EXPECT_EQ(KinodynamicAstar2D::NO_PATH, run(initial));
    setDistance(0.15, 0.05, 0.2);
    EXPECT_EQ(KinodynamicAstar2D::REACH_END, run(initial));
  }
}

TEST_F(Legacy, legacy_retry) {
  ASSERT_NO_FATAL_FAILURE(enterGeneration());
  fillDistance(0.1);
  const Vector3d goal = fsm.end_pt_;
  tick();
  ASSERT_EQ(2u, events.searches.size());
  EXPECT_TRUE(events.searches.front().initial);
  EXPECT_FALSE(events.searches.back().initial);
  for (const auto& search : events.searches) {
    EXPECT_EQ(0, search.used_nodes);
    EXPECT_EQ(KinodynamicAstar2D::NO_PATH, search.result);
  }
  EXPECT_TRUE(events.trajectories.empty());
  EXPECT_TRUE(fsm.have_target_);
  EXPECT_EQ(goal, fsm.end_pt_);
  EXPECT_EQ(KinoReplanFSM::GEN_NEW_TRAJ, fsm.exec_state_);
}

TEST_F(Legacy, legacy_goal) {
  ASSERT_NO_FATAL_FAILURE(enterGeneration());
  executing();
  const double height = fsm.end_pt_.z();
  manager().plan_data_.topo_guide_path_ = {fsm.start_pt_, fsm.end_pt_};
  fillDistance(0.35);
  setDistance(5.05, 0.05, 0.2);
  setDistance(5.55, 0.05, 0.4);
  setDistance(7.05, 0.05, 0.5);
  runTimer(fsm.safety_timer_);
  EXPECT_EQ(KinoReplanFSM::REPLAN_TRAJ, fsm.exec_state_);
  EXPECT_NEAR(7.05, fsm.end_pt_.x(), 1e-8);
  EXPECT_NEAR(0.05, fsm.end_pt_.y(), 1e-8);
  EXPECT_DOUBLE_EQ(height, fsm.end_pt_.z());
  EXPECT_TRUE(manager().plan_data_.topo_guide_path_.empty());
  EXPECT_TRUE(fsm.have_target_);
}

TEST_F(Legacy, blocked_goal_before_first_plan_has_no_trajectory_to_sample) {
  ASSERT_NO_FATAL_FAILURE(enterGeneration());
  fillDistance(.1);
  runTimer(fsm.safety_timer_);
  EXPECT_EQ(KinoReplanFSM::GEN_NEW_TRAJ, fsm.exec_state_);
  EXPECT_TRUE(fsm.have_target_);
  EXPECT_EQ(0, events.replans);
}

TEST_F(Legacy, legacy_ahead) {
  ASSERT_NO_FATAL_FAILURE(enterGeneration());
  executing();
  double distance = -1;
  setDistance(6.55, 0.05, 0.1);
  setDistance(3.05, 0.05, 0.15);
  EXPECT_TRUE(manager().checkTrajCollision(distance));
  runTimer(fsm.safety_timer_);
  EXPECT_EQ(KinoReplanFSM::EXEC_TRAJ, fsm.exec_state_);
  setDistance(3.05, 0.05, 0.1);
  auto elapsed = [&] { return (ros::Time::now() - manager().local_data_.start_time_).toSec(); };
  const double t_before = elapsed();
  EXPECT_FALSE(manager().checkTrajCollision(distance));
  // Previous radius is a multiple of 0.02, one sample before entering x >= 3.
  EXPECT_NEAR(std::round(distance / 0.02), distance / 0.02, 1e-6);
  EXPECT_LT(0.05 + t_before + distance, 3.0 + 1e-8);
  EXPECT_GE(0.05 + elapsed() + distance + 0.02, 3.0 - 1e-8);
  runTimer(fsm.safety_timer_);
  EXPECT_EQ(KinoReplanFSM::REPLAN_TRAJ, fsm.exec_state_);
}

TEST_F(Legacy, legacy_retime) {
  ASSERT_NO_FATAL_FAILURE(enterGeneration());
  // Force persistent infeasibility at the manager's final time check while
  // leaving the search and the optimizer at their normal acceleration limits.
  manager().pp_.max_acc_ = 0.001;
  tick();
  ASSERT_EQ(1u, events.trajectories.size());
  EXPECT_FALSE(events.initially_feasible);
  ASSERT_EQ(3u, events.retimed_knots.size());
  auto& info = manager().local_data_;
  // Without trajectory dumps, the unconstrained comparison is unused.
  // The temporary spline shown in RViz still comes from the yaw pass.
  EXPECT_EQ(0,manager().bspline_optimizers_[0]->getControlPoints().size());
  EXPECT_TRUE(info.position_traj_tmp_.getControlPoint().isApprox(
      manager().bspline_optimizers_[5]->getControlPoints()));
  const auto& knots = events.retimed_knots.back();
  ASSERT_TRUE(info.position_traj_.getKnot().isApprox(knots));
  ASSERT_GT(knots.size(), 7);
  EXPECT_NEAR(knots[knots.size() - 4] - knots[3], info.duration_, 1e-8);
  EXPECT_NEAR(info.duration_, info.velocity_traj_.getTimeSum(), 1e-8);
  EXPECT_NEAR(info.duration_, info.acceleration_traj_.getTimeSum(), 1e-8);
  // Finite differences at interior times check derivatives independently.
  const double h = 1e-4;
  for (double fraction : {0.2, 0.51, 0.8}) {
    const double t = fraction * info.duration_;
    auto& p = info.position_traj_;
    const Vector3d left = p.evaluateDeBoorT(t - h), right = p.evaluateDeBoorT(t + h);
    const Vector3d velocity = (right - left) / (2 * h);
    const Vector3d acceleration = (right + left - 2 * p.evaluateDeBoorT(t)) / (h * h);
    EXPECT_LT((info.velocity_traj_.evaluateDeBoorT(t) - velocity).norm(), 1e-5);
    EXPECT_LT((info.acceleration_traj_.evaluateDeBoorT(t) - acceleration).norm(), 1e-5);
  }
}

TEST_F(Legacy, spline_dumps_use_one_sample_grid_including_both_endpoints) {
  char dir[] = "/tmp/tgh-spline-XXXXXX";
  ASSERT_NE(nullptr, mkdtemp(dir));
  auto& planner = manager();
  planner.src_file = std::string(dir) + "/";
  Eigen::MatrixXd points = Eigen::MatrixXd::Zero(4, 3);
  points.col(0) << 0., .2, .4, .6;
  points.col(1) << 0., 0., .1, .3;
  for (double duration : {.5, .025}) {
    NonUniformBspline path(points, 3, duration);
    NonUniformBspline yaw(points.leftCols(1), 3, duration);
    planner.saveBsplineInfo(path, "sample");
    planner.saveYawBsplineInfo(yaw, "sample");
    for (const auto* name : {"curv", "w", "angle", "angle_vel"}) {
      SCOPED_TRACE(name);
      std::ifstream file(planner.src_file + name + "_sample.txt");
      double value, t;
      int samples = 0;
      while (file >> value >> t) {
        EXPECT_TRUE(std::isfinite(value));
        EXPECT_NEAR(samples * std::min(.05, duration), t, 1e-9);
        ++samples;
      }
      EXPECT_EQ(duration == .5 ? 11 : 2, samples);
    }
  }
  points.row(1) = points.row(0);
  NonUniformBspline stopped(points, 3, .5);
  planner.saveBsplineInfo(stopped, "stationary");
  std::ifstream rates(planner.src_file + "ctrlYawDot_stationary.txt");
  double rate = 0.;
  EXPECT_TRUE(bool(rates >> rate));
  EXPECT_DOUBLE_EQ(0., rate);
  std::filesystem::remove_all(dir);
}

TEST_F(Legacy, legacy_yaw) {
  auto& info = manager().local_data_;
  Eigen::MatrixXd points = Eigen::MatrixXd::Zero(7, 3);
  for (int i = 0; i < points.rows(); ++i) points(i, 0) = 0.25 * i;
  info.position_traj_.setUniformBspline(points, 3, 0.25);
  info.velocity_traj_ = info.position_traj_.getDerivative();
  ASSERT_DOUBLE_EQ(1.0, info.position_traj_.getTimeSum());
  manager().planYaw(Vector3d::Zero());
  EXPECT_EQ(4 + 3, info.yaw_traj_.getControlPoint().rows());
  EXPECT_DOUBLE_EQ(0.25, info.yaw_traj_.getInterval());
  EXPECT_DOUBLE_EQ(1.0, info.yaw_traj_.getTimeSum());
  EXPECT_TRUE(info.yaw_traj_.getControlPoint().allFinite());
}
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "test_legacy");
  testing::InitGoogleTest(&argc, argv);
  ros::NodeHandle keep_ros_alive;
  return RUN_ALL_TESTS();
}
