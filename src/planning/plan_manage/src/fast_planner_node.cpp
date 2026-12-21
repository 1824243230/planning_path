/**
* This file is part of Fast-Planner.
*
* Copyright 2019 Boyu Zhou, Aerial Robotics Group, Hong Kong University of Science and Technology, <uav.ust.hk>
* Developed by Boyu Zhou <bzhouai at connect dot ust dot hk>, <uv dot boyuzhou at gmail dot com>
* for more information see <https://github.com/HKUST-Aerial-Robotics/Fast-Planner>.
* If you use this code, please cite the respective publications as
* listed on the above website.
*
* Fast-Planner is free software: you can redistribute it and/or modify
* it under the terms of the GNU Lesser General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* Fast-Planner is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU Lesser General Public License
* along with Fast-Planner. If not, see <http://www.gnu.org/licenses/>.
*/



#include <cmath>
#include <ros/ros.h>
#include <visualization_msgs/Marker.h>

#include <plan_manage/kino_replan_fsm.h>
#include <plan_manage/topo_replan_fsm.h>

#include <plan_manage/backward.hpp>
namespace backward {
backward::SignalHandling sh;
}



namespace {
bool validateResearch(const ros::NodeHandle& nh) {
  if (!nh.param("research/enabled", false)) return true;

  bool read_only, optimize_time;
  if (!nh.param("/use_sim_time", false) || !nh.param("research/sim_pose", false) ||
      nh.param("research/diff_model", true) || !nh.param("fsm/B_Spline_LocalPlanner", false) ||
      !nh.param("manager/only2D", false) || !nh.param("sdf_map/need_map_2D", false) ||
      nh.param("sdf_map/perception_data_type", -1) != 2 ||
      nh.param("manager/dynamic_environment", -1) != 0 || nh.param("planner_node/planner", -1) != 1 ||
      !nh.getParam("research/read_only", read_only) ||
      !nh.getParam("research/time_optimization", optimize_time)) {
    ROS_FATAL("Research requires the simulated 2D bicycle and point-cloud B-spline planner");
    return false;
  }

  const ros::NodeHandle config(nh, "research");
  const auto corridor = config.param<std::string>("corridor", "");
  const auto strategy = config.param<std::string>("strategy", "");
  const auto variant = config.param<std::string>("variant", "");
  const double weight = config.param("margin_weight", -1.0);
  if ((corridor != "C0" && corridor != "C1" && corridor != "C2" && corridor != "C3") ||
      (strategy != "P1" && strategy != "P2" && strategy != "P3") ||
      (variant != "standard" && variant != "prediction" && variant != "A") ||
      !std::isfinite(weight) || weight < 0 || config.param("max_routes", 0) < 1 ||
      config.param("max_windows", 0) < 1) {
    ROS_FATAL("Invalid research strategy, corridor or candidate limits");
    return false;
  }

  for (const auto key : {"wheel_base", "steering_deg", "max_vel", "max_acc", "ddelta_max",
                         "brake_decel", "hold_s", "reaction_s", "horizon_s", "max_age_s",
                         "control_timeout_s", "odom_timeout_s", "grid_s", "budget_ms", "reserve_ms",
                         "obstacle_speed", "obstacle_accel", "position_error", "velocity_error",
                         "hidden_speed", "hidden_radius", "body_radius", "tracking_error",
                         "timing_error", "lost_after"}) {
    double value;
    if (!config.getParam(key, value) || !std::isfinite(value) || value <= 0) {
      ROS_FATAL("Missing or invalid research/%s", key);
      return false;
    }
  }
  const auto get = [&](const char* key) { return config.param(key, 0.0); };
  if (!(get("hidden_min_radius") >= 0 && get("hidden_min_radius") <= get("hidden_radius")) ||
      config.param("confirmation", 0) < 1 || get("steering_deg") >= 90 || get("brake_decel") > get("max_acc") ||
      get("max_vel") != nh.param("manager/max_vel", 0.0) ||
      get("max_acc") != nh.param("manager/max_acc", 0.0) ||
      get("wheel_base") != nh.param("search_2D/wheel_base", 0.0) ||
      get("steering_deg") != nh.param("search_2D/steering_angle", 0.0) ||
      get("reserve_ms") >= get("budget_ms") ||
      get("horizon_s") < get("max_age_s") + get("reaction_s") + get("control_timeout_s") +
                         get("max_vel") / get("brake_decel") + get("hold_s")) {
    ROS_FATAL("Inconsistent research vehicle, braking horizon or planning budget");
    return false;
  }
  ROS_INFO_STREAM("Research " << corridor << "/" << strategy << " " << variant
                  << ", time optimization=" << optimize_time << ", read only=" << read_only
                  << ", budget=" << get("budget_ms") << " ms");
  return true;
}
}  // namespace

namespace tgh { int runResearch(ros::NodeHandle& nh); }

int main(int argc, char** argv) {
  ros::init(argc, argv, "fast_planner_node");
  ros::NodeHandle nh("~");
  if (!validateResearch(nh)) return 1;
  if (nh.param("research/enabled", false)) return tgh::runResearch(nh);

  int planner;
  nh.param("planner_node/planner", planner, -1);

  fast_planner::TopoReplanFSM topo_replan;
  fast_planner::KinoReplanFSM kino_replan;

  if (planner == 1) {
    kino_replan.init(nh);
  } else if (planner == 2) {
    topo_replan.init(nh);
  }

  ros::Duration(1.0).sleep();
  ros::spin();

  return 0;
}
