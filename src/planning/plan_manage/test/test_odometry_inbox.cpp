#include "plan_manage/odometry_inbox.h"
#include <gtest/gtest.h>
#include <vector>

namespace {
TEST(OdometryInbox, MonitorRunsBeforeQueuedMapAndOdometryCallbacks) {
  ros::NodeHandle nh;
  auto pub=nh.advertise<nav_msgs::Odometry>("/odom_world",64);
  tgh::OdometryInbox inbox(nh);
  std::vector<ros::Time> applied;
  auto consume=[&](const nav_msgs::OdometryConstPtr& msg) {
    applied.push_back(msg->header.stamp);
    return msg->pose.pose.orientation.w==1;
  };
  auto send=[&](int ms,bool valid=true) {
    ros::Time::setNow(ros::Time(2,ms*1000000));
    auto msg=boost::make_shared<nav_msgs::Odometry>();
    msg->header.stamp=ros::Time::now();
    msg->pose.pose.orientation.w=valid?1:2;
    pub.publish(msg);
  };
  ASSERT_EQ(1u,pub.getNumSubscribers());
  send(0);
  inbox.poll(consume);
  ASSERT_EQ(1u,applied.size());

  // Simulate 120 ms of map work while /clock advances. Leave the global
  // queue entirely unserviced until the monitor has evaluated the state.
  for(int i=5;i<=120;i+=5)send(i);
  const auto tick=inbox.poll(consume);
  ASSERT_EQ(25u,applied.size());
  EXPECT_EQ(tick,applied.back());
  EXPECT_EQ(tick,inbox.stamp());
  EXPECT_EQ(tick,inbox.receipt());
  EXPECT_TRUE(inbox.fresh(tick,.1));
  send(175,false);
  inbox.poll(consume);
  EXPECT_EQ(tick,inbox.stamp());
  EXPECT_TRUE(inbox.fresh(tick+ros::Duration(0,100000000),.1));
  EXPECT_FALSE(inbox.fresh(tick+ros::Duration(0,100000001),.1));
  EXPECT_FALSE(inbox.fresh(tick-ros::Duration(0,1),.1));
}

TEST(OdometryInbox, FutureBurstCannotDisplaceCurrentSamplesOrSurviveRewind) {
  ros::NodeHandle nh;
  auto pub=nh.advertise<nav_msgs::Odometry>("/odom_world",64);
  tgh::OdometryInbox inbox(nh);
  std::vector<ros::Time> applied;
  auto consume=[&](const nav_msgs::OdometryConstPtr& msg) {
    applied.push_back(msg->header.stamp);
    return true;
  };
  ros::Time::setNow(ros::Time(5,0));
  for(int i=0;i<64;++i) {
    auto msg=boost::make_shared<nav_msgs::Odometry>();
    msg->header.stamp=ros::Time(6,i);
    pub.publish(msg);
  }
  inbox.poll(consume);
  EXPECT_TRUE(applied.empty());
  for(int i:{3,1,1,2}) {
    auto msg=boost::make_shared<nav_msgs::Odometry>();
    msg->header.stamp=ros::Time(4,i);
    pub.publish(msg);
  }
  inbox.poll(consume);
  ASSERT_EQ(3u,applied.size());
  EXPECT_EQ(ros::Time(4,1),applied[0]);
  EXPECT_EQ(ros::Time(4,3),applied[2]);
  ros::Time::setNow(ros::Time(1,0));
  inbox.poll(consume);
  EXPECT_TRUE(inbox.stamp().isZero());
  ros::Time::setNow(ros::Time(7,0));
  inbox.poll(consume);
  EXPECT_EQ(3u,applied.size());
}
}  // namespace

int main(int argc,char** argv) {
  ros::init(argc,argv,"test_odometry_inbox");
  testing::InitGoogleTest(&argc,argv);
  ros::NodeHandle keep_alive;
  return RUN_ALL_TESTS();
}
