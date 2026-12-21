#pragma once

#include <algorithm>
#include <string>
#include <gazebo_msgs/ModelState.h>
#include <gazebo_msgs/ModelStates.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>

class GazeboInfoProcess {
public:
    explicit GazeboInfoProcess(ros::NodeHandle& nh) {
        nh.param("simulator/offset_gazebo_world_x", offset_x_, 40.0);
        nh.param("simulator/offset_gazebo_world_y", offset_y_, 40.0);
        nh.param("simulator/offset_gazebo_world_z", offset_z_, 0.0);
        nh.param<std::string>("simulator/robot_model_name", state_.model_name, "simple_box");
        nh.param<std::string>("simulator/reference_frame", state_.reference_frame, "world");

        // Gazebo advertises set_model_state before spawn_model inserts the car.
        // Wait for the actual model without blocking the nodelet callback queue.
        state_pub_ = nh.advertise<gazebo_msgs::ModelState>("/gazebo/set_model_state", 10);
        models_sub_ = nh.subscribe("/gazebo/model_states", 1, &GazeboInfoProcess::onModels, this);
    }

    void pubRobotState(const nav_msgs::Odometry& msg) {
        if (!ready_) return;
        state_.pose = msg.pose.pose;
        state_.pose.position.x += offset_x_;
        state_.pose.position.y += offset_y_;
        state_.pose.position.z += offset_z_;
        state_.twist = msg.twist.twist;
        state_pub_.publish(state_);
    }

private:
    void onModels(const gazebo_msgs::ModelStates::ConstPtr& msg) {
        const auto& names = msg->name;
        if (std::find(names.begin(), names.end(), state_.model_name) == names.end()) return;
        ready_ = true;
        models_sub_.shutdown();
    }

    double offset_x_, offset_y_, offset_z_;
    bool ready_ = false;
    gazebo_msgs::ModelState state_;
    ros::Publisher state_pub_;
    ros::Subscriber models_sub_;
};
