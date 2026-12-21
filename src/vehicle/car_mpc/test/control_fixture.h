#pragma once

#include <car_msgs/CarCmd.h>
#include <gtest/gtest.h>
#include <nav_msgs/Odometry.h>
#include <plan_manage/Bspline.h>
#include <ros/ros.h>
#include <rosgraph_msgs/Clock.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int64.h>
#include <std_msgs/String.h>

// Real nodelet, synthetic clock and sensors. Spin only on wall time.
class Control : public ::testing::Test {
 protected:
  ros::NodeHandle node;
  ros::Publisher clock = node.advertise<rosgraph_msgs::Clock>("/clock", 1, true);
  ros::Publisher odometry = node.advertise<nav_msgs::Odometry>("/car_odom", 1);
  ros::Publisher plans = node.advertise<plan_manage::Bspline>("/planning/bspline", 1);
  ros::Publisher revoke = node.advertise<std_msgs::Int64>("/tgh_research/invalidate_through", 1);
  ros::Publisher reset = node.advertise<std_msgs::Empty>("/car_simulator/mpc_pause", 1);
  std::vector<int64_t> ids;
  std::vector<car_msgs::CarCmd> commands;
  std::string state;
  ros::Subscriber cmd_sub = node.subscribe<car_msgs::CarCmd>("/car/cmd", 100,
      [this](const car_msgs::CarCmd::ConstPtr& msg) { commands.push_back(*msg); });
  ros::Subscriber active_sub = node.subscribe<std_msgs::Int64>("/tgh_research/active", 10,
      [this](const std_msgs::Int64::ConstPtr& msg) { ids.push_back(msg->data); });
  ros::Subscriber status_sub = node.subscribe<std_msgs::String>("/tgh_research/control", 10,
      [this](const std_msgs::String::ConstPtr& msg) { state = msg->data; });

  void pump(double delay = 0.03) {
    ros::WallDuration(delay).sleep();
    ros::spinOnce();
  }

  void SetUp() override {
    for (int i = 0; i < 200 && (!plans.getNumSubscribers() || !odometry.getNumSubscribers() ||
                                !cmd_sub.getNumPublishers() || !reset.getNumSubscribers()); ++i)
      pump();
    ASSERT_GT(plans.getNumSubscribers(), 0u);
    ASSERT_GT(odometry.getNumSubscribers(), 0u);
    ASSERT_GT(cmd_sub.getNumPublishers(), 0u);
    pump(0.1);
    reset.publish(std_msgs::Empty());
    pump();
    ids.clear();
    commands.clear();
  }

  void tick(double t, double speed = 0.0, bool fresh = true, double age = 0.0) {
    rosgraph_msgs::Clock now;
    now.clock.fromSec(t);
    if (fresh) {
      nav_msgs::Odometry msg;
      msg.header.stamp = now.clock - ros::Duration(age);
      msg.pose.pose.orientation.w = 1.0;
      msg.twist.twist.linear.x = speed;
      odometry.publish(msg);
      pump(0.01);
    }
    clock.publish(now);
    pump();
  }

  static plan_manage::Bspline line(int64_t id, double start, double speed = 0.5) {
    plan_manage::Bspline msg;
    msg.order = 3;
    msg.traj_id = id;
    msg.start_time.fromSec(start);
    msg.yaw_dt = 0.5;
    msg.yaw_pts.assign(8, 0.0);
    msg.pos_pts.resize(8);
    for (int i = 0; i < 8; ++i)
      msg.pos_pts[i].x = speed * (i - 1) * 0.5;
    for (int i = 0; i < 12; ++i)
      msg.knots.push_back((i - 3) * 0.5);
    return msg;
  }

  void invalidate(int64_t id) {
    std_msgs::Int64 msg;
    msg.data = id;
    revoke.publish(msg);
    pump();
  }

  void submit(const plan_manage::Bspline& msg) {
    plans.publish(msg);
    pump();
  }
};
