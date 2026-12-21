#pragma once

#include <nav_msgs/Odometry.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <map>

namespace tgh {
// A private queue lets the monitor consume packets already received while
// map callbacks were running. Only the monitor thread touches this state.
class OdometryInbox {
 public:
  explicit OdometryInbox(ros::NodeHandle nh) {
    nh.setCallbackQueue(&callbacks_);
    subscription_=nh.subscribe("/odom_world",capacity,&OdometryInbox::receive,this,
                               ros::TransportHints().tcpNoDelay());
  }

  template<class Accept>
  ros::Time poll(Accept accept) {
    callbacks_.callAvailable(ros::WallDuration(0));
    const auto time=ros::Time::now();
    if(time<clock_) {
      pending_.clear();
      stamp_=receipt_=ros::Time();
    }
    clock_=time;
    // /clock can lag behind a whole burst during replay. Do not let a
    // future sample authorize motion or count as a standstill observation.
    auto it=pending_.begin();
    while(it!=pending_.end() && it->first<=time) {
      if(it->first>stamp_ && accept(it->second.msg)) {
        stamp_=it->first;
        receipt_=it->second.receipt;
      }
      it=pending_.erase(it);
    }
    while(pending_.size()>capacity)pending_.erase(std::prev(pending_.end()));
    return time;
  }

  bool fresh(ros::Time time,double timeout) const {
    return !stamp_.isZero() && time>=stamp_ && time-stamp_<=ros::Duration(timeout);
  }
  ros::Time stamp() const {return stamp_;}
  ros::Time receipt() const {return receipt_;}

 private:
  static constexpr unsigned capacity=64;
  struct Sample {nav_msgs::OdometryConstPtr msg;ros::Time receipt;};
  ros::CallbackQueue callbacks_;
  ros::Subscriber subscription_;
  std::map<ros::Time,Sample> pending_;
  ros::Time clock_,stamp_,receipt_;

  void receive(const ros::MessageEvent<nav_msgs::Odometry const>& event) {
    const auto msg=event.getMessage();
    pending_.emplace(msg->header.stamp,Sample{msg,event.getReceiptTime()});
  }
};
}  // namespace tgh
