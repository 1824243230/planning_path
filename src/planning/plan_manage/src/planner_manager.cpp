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



#include <algorithm>
#include <filesystem>
#include <plan_manage/planner_manager.h>
#include <thread>
#include <fstream>

#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>
// #include <glog/logging.h>

bool save_info_ = 0;

double Mod2Pi(const double &x) {
    double v = fmod(x, 2 * M_PI);
    if (v < -M_PI) {
        v += 2.0 * M_PI;
    } else if (v > M_PI) {
        v -= 2.0 * M_PI;
    }
    return v;
}
void calCtrlPtAngleAndVel(vector<double>& yaw_angle, vector<double>& yaw_angle_vel,
                          vector<double>& yaw_angle_vel_constraints,
                          const Eigen::MatrixXd& ctrl_pts, const double & ts);
vector<Eigen::Vector3d> matrixToVectors(const Eigen::MatrixXd& ctrl_pts) {
  vector<Eigen::Vector3d> ctrl_q;
  for (int i = 0; i < ctrl_pts.rows(); ++i) {
    ctrl_q.push_back(ctrl_pts.row(i));
  }
  return ctrl_q;
}
void saveVectorToFile(const std::vector<double>& vec, const double& dt, const std::string& filename) {
    // 创建输出文件流对象
    std::ofstream outFile(filename);
    // 检查文件是否成功打开
    if (!outFile) {
        std::cerr << "Error opening file for writing: " << filename << std::endl;
        return;
    }
    // 将vector中的每个元素写入文件
    int iter = 0;
    for (const double& value : vec) {
        outFile << value << " " << iter * dt << "\n";
        iter ++;
    }
    // 关闭文件
    outFile.close();
    // 检查文件是否成功关闭
    if (!outFile) {
        std::cerr << "Error closing file: " << filename << std::endl;
    }
}

void saveVector3dToFile(const std::vector<Eigen::Vector3d>& vec, const double& dt, 
                        const std::string& filename) {
    // 创建输出文件流对象
    std::ofstream outFile(filename);
    // 检查文件是否成功打开
    if (!outFile) {
        std::cerr << "Error opening file for writing: " << filename << std::endl;
        return;
    }
    // 将vector中的每个元素写入文件
    int iter = 0;
    for (const Eigen::Vector3d& value : vec) {
        outFile << value.x() << " " << value.y() << " " << value.z() << " "<< iter * dt << "\n";
        iter ++;
    }
    // 关闭文件
    outFile.close();
    // 检查文件是否成功关闭
    if (!outFile) {
        std::cerr << "Error closing file: " << filename << std::endl;
    }
}


void savePointsToFile(const std::vector<Eigen::Vector3d>& points, const std::string& filename) {
    // 创建输出文件流对象
    std::ofstream outFile(filename);
    // 检查文件是否成功打开
    if (!outFile) {
        std::cerr << "Error opening file for writing: " << filename << std::endl;
        return;
    }
    // 将vector中的每个元素写入文件
    int iter = 0;
    for (const Eigen::Vector3d& pt : points) {
        outFile << pt(0) << " " << pt(1) << "\n";
        iter ++;
    }
    // 关闭文件
    outFile.close();
    // 检查文件是否成功关闭
    if (!outFile) {
        std::cerr << "Error closing file: " << filename << std::endl;
    }
}

std::vector<double> calculateCurvature(const std::vector<Eigen::Vector3d>& points) {
    std::vector<double> curvatures;
    size_t num_points = points.size();
    // curvatures.push_back(0.0);
    for (size_t i = 1; i < num_points - 1; ++i) {
        Eigen::Vector3d p_prev = points[i - 1];
        Eigen::Vector3d p_curr = points[i];
        Eigen::Vector3d p_next = points[i + 1];

        // 向量计算
        double v1_x = p_curr(0) - p_prev(0);
        double v1_y = p_curr(1) - p_prev(1);
        double v2_x = p_next(0) - p_curr(0);
        double v2_y = p_next(1) - p_curr(1);

        // 向量长度
        double s1 = std::sqrt(v1_x * v1_x + v1_y * v1_y);
        double s2 = std::sqrt(v2_x * v2_x + v2_y * v2_y);

        // 向量夹角
        double dot_product = v1_x * v2_x + v1_y * v2_y;
        double cos_phi = dot_product / (s1 * s2);
        cos_phi = std::max(-1.0, std::min(1.0, cos_phi));  // 防止浮点数误差超出范围
        double phi = std::acos(cos_phi);

        // 曲率计算
        double curvature = phi / ((s1 + s2) / 2);
        curvatures.push_back(curvature);
    }
    // curvatures.push_back(0.0);
    return curvatures;
}

std::vector<Eigen::Vector3d> calVelFromGeoPath(const std::vector<Eigen::Vector3d>& path, double dt)
{
  std::vector<Eigen::Vector3d> vecVel;
  for(int i = 0; i < path.size() - 1; ++i)
  {
    vecVel.push_back((path[i+1] - path[i]) / dt);
  }
  return vecVel;
}

namespace fast_planner {

// SECTION interfaces for setup and query

FastPlannerManager::FastPlannerManager() {}

FastPlannerManager::~FastPlannerManager() { std::cout << "des manager" << std::endl; }

void FastPlannerManager::initPlanModules(ros::NodeHandle& nh) {
  /* read algorithm parameters */

  nh.param("manager/max_vel", pp_.max_vel_, -1.0);
  nh.param("manager/max_acc", pp_.max_acc_, -1.0);
  nh.param("manager/max_jerk", pp_.max_jerk_, -1.0);
  nh.param("manager/dynamic_environment", pp_.dynamic_, 0);
  nh.param("manager/clearance_threshold", pp_.clearance_, -1.0);
  nh.param("manager/local_segment_length", pp_.local_traj_len_, -1.0);
  nh.param("manager/control_points_distance", pp_.ctrl_pt_dist, -1.0);

  bool use_geometric_path, use_kinodynamic_path, use_topo_path, use_optimization, use_active_perception;
  nh.param("manager/use_geometric_path", use_geometric_path, false);
  nh.param("manager/use_kinodynamic_path", use_kinodynamic_path, false);
  nh.param("manager/use_topo_path", use_topo_path, false);
  nh.param("manager/use_optimization", use_optimization, false);
  nh.param("manager/only2D", only2D_, false);
  nh.param("manager/save_traj_info", save_info_, false);
  if (save_info_) {
    const std::filesystem::path root = nh.param<std::string>("manager/FilePath", "./");
    const auto output = root / "bspline_data";
    std::error_code error;
    std::filesystem::create_directories(output, error);
    if (error) {
      ROS_ERROR_STREAM("Cannot create " << output << ": " << error.message());
      save_info_ = false;
    } else {
      src_file = output.string() + "/";
    }
  }
  local_data_.traj_id_ = 0;
  sdf_map_.reset(new SDFMap(nh));
  sdf_map_->initMap();
  sdf_map_->setNeed2DMap(only2D_);
  edt_environment_.reset(new EDTEnvironment);
  edt_environment_->setMap(sdf_map_);

  if(pp_.dynamic_)
  {
    obj_predictor_.reset(new ObjPredictor(nh));
    obj_predictor_->init();
    // The predictor updates these shared containers in place. They must
    // be available even when planning precedes the first safety timer.
    edt_environment_->setObjPrediction(obj_predictor_->getPredictionTraj());
    edt_environment_->setObjScale(obj_predictor_->getObjScale());
  }


  if (use_geometric_path) {
    geo_path_finder_.reset(new Astar);
    geo_path_finder_->setParam(nh);
    geo_path_finder_->setEnvironment(edt_environment_);
    geo_path_finder_->init();
  }

  if (use_kinodynamic_path) {
    kino_path_finder_.reset(new KinodynamicAstar2D());
    kino_path_finder_->setEnvironment(edt_environment_);
    kino_path_finder_->setParam(nh);
    kino_path_finder_->init();
  }

  if (use_optimization) {
    bspline_optimizers_.resize(10);
    for (int i = 0; i < 10; ++i) {
      bspline_optimizers_[i].reset(new BsplineOptimizer);
      bspline_optimizers_[i]->setParam(nh);
      bspline_optimizers_[i]->setEnvironment(edt_environment_);
      if(only2D_) bspline_optimizers_[i]->setOnly2D();
    }
  }

  if (use_topo_path) {
    topo_prm_.reset(new TopologyPRM);
    topo_prm_->setEnvironment(edt_environment_);
    topo_prm_->init(nh);
    topo_prm_->setOnly2D(only2D_);
  }
}

void FastPlannerManager::setGlobalWaypoints(vector<Eigen::Vector3d>& waypoints) {
  plan_data_.global_waypoints_ = waypoints;
}

bool FastPlannerManager::hasTrajectoryClearance(Eigen::Vector3d point, double elapsed, double clearance) const {
  const double time = predictionTime(local_data_.start_time_ + ros::Duration(elapsed));
  const double distance = edt_environment_->evaluateCoarseEDT(point, time, only2D_);
  return std::isfinite(distance) && distance >= clearance;
}

// 每隔 0.02 秒检查一次。发生碰撞时返回上一采样点距当前位置的直线距离。
bool FastPlannerManager::checkTrajCollision(double& distance) {

  double t_now = (ros::Time::now() - local_data_.start_time_).toSec();

  double tm, tmp;
  local_data_.position_traj_.getTimeSpan(tm, tmp);
  Eigen::Vector3d cur_pt = local_data_.position_traj_.evaluateDeBoor(tm + t_now);

  double          radius = 0.0;
  Eigen::Vector3d fut_pt;
  double          fut_t = 0.02;

  while (radius < 6.0 && t_now + fut_t < local_data_.duration_) {
    fut_pt = local_data_.position_traj_.evaluateDeBoor(tm + t_now + fut_t);

    if (!hasTrajectoryClearance(fut_pt, t_now + fut_t, .15)) {
      distance = radius;
      return false;
    }

    radius = (fut_pt - cur_pt).norm();
    fut_t += 0.02;
  }

  return true;
}

// !SECTION

// SECTION kinodynamic replanning

void FastPlannerManager::TopoPathReplan(Eigen::Vector3d start_pt, Eigen::Vector3d end_pt,
                                        Eigen::Vector3d start_yaw, vector<Eigen::Vector3d>& start_change)
{
    start_yaw(0) = Mod2Pi(start_yaw(0));
    ROS_INFO("[Topo]: ---------");
    plan_data_.clearTopoPaths();
    Eigen::Vector3d start_pt_forward = start_pt;
    start_pt_forward(2) = start_yaw(0);
    topo_prm_->setStartChange(start_change);
    list<GraphNode::Ptr>            graph;
    vector<vector<Eigen::Vector3d>> raw_paths, filtered_paths, select_paths;
    topo_prm_->findVoroPaths(start_pt_forward, end_pt, vector<Eigen::Vector3d>(), vector<Eigen::Vector3d>(), 
                             graph, raw_paths, filtered_paths, select_paths);
    // topo_prm_->findTopoPaths(start_pt_forward, end_pt, vector<Eigen::Vector3d>(), vector<Eigen::Vector3d>(), 
    //                          graph, raw_paths, filtered_paths, select_paths);
    topo_prm_->preprocess();
    plan_data_.addTopoPaths(graph, raw_paths, topo_prm_->getPathContainer(2), topo_prm_->getPathContainer(1));
    plan_data_.voronoi_paths_ = topo_prm_->getVoroPathsForPub();
    // plan_data_.topo_guide_path_ = topo_prm_->findDubinsShots(start_pt_forward, 0.5 * kino_path_finder_->getSteerRadius());
    vector<Eigen::Vector3d> path_pts_sprase;
    plan_data_.topo_guide_path_ = topo_prm_->findGuidePath(start_pt_forward, path_pts_sprase);
    plan_data_.topo_sample_area_ = topo_prm_->getSampleArea();
    plan_data_.waypoint_ = topo_prm_->generateWayPoint(plan_data_.topo_guide_path_, start_pt);
}


bool FastPlannerManager::kinodynamicReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                           Eigen::Vector3d start_acc, Eigen::Vector3d end_pt,
                                           Eigen::Vector3d end_vel,
                                           Eigen::Vector3d start_yaw, Eigen::Vector3d end_yaw,
                                           vector<Eigen::Vector3d>& start_change) {

  std::cout << "[kino replan]: -----------------------" << std::endl;
  cout << "start: position: " << start_pt.transpose() << ", vel: " << start_vel.transpose() << ", acc: "
       << start_acc.transpose() << "\ngoal: position: " << end_pt.transpose() << ", vel: " << end_vel.transpose()
       << endl;

  if ((start_pt - end_pt).norm() < 0.2) {
    cout << "Close goal" << endl;
    return false;
  }

  ros::Time t1, t2;

  local_data_.start_time_ = ros::Time::now();
  double t_search = 0.0, t_opt = 0.0, t_adjust = 0.0, t_topo = 0.0;;

  Eigen::Vector3d init_pos = start_pt;
  Eigen::Vector3d init_vel = start_vel;
  Eigen::Vector3d init_acc = start_acc;

  // kinodynamic path searching

  t1 = ros::Time::now();
  if(only2D_)
  {
    start_pt(2) = edt_environment_->sdf_map_->getGroundHeight() + 0.5;
    start_vel(2) = 0.0;
    start_acc(2) = 0.0;
    end_pt(2) = edt_environment_->sdf_map_->getGroundHeight() + 0.5;
    end_vel(2) = 0.0;
    start_yaw(0) = Mod2Pi(start_yaw(0));
    end_yaw(0) = Mod2Pi(end_yaw(0));
  }
  
  t_topo = (ros::Time::now() - t1).toSec();
  t1                    = ros::Time::now(); //更新当前时间
  if (!plan_data_.topo_guide_path_.empty()) {
    last_guide_ = plan_data_.topo_guide_path_;
  } else if (!last_guide_.empty()) {
    ROS_WARN("[Topo]: Reusing the previous guide for this goal.");
  }
  kino_path_finder_->reset();
  kino_path_finder_->setGuidePath(last_guide_);
  const double stamp = predictionTime(local_data_.start_time_);
  const auto search = [&](bool initial) {
    return kino_path_finder_->search(start_pt, start_vel, start_acc, start_yaw(0),
                                     end_pt, end_vel, end_yaw(0), initial, pp_.dynamic_, stamp);
  };
  int status = search(true);
  if (status == KinodynamicAstar2D::NO_PATH) {
    cout << "[kino replan]: kinodynamic search fail!" << endl;

    // 重试时允许重新选择首段控制，保持相同的起始位置、航向和速度。
    kino_path_finder_->reset();
    status = search(false);

    if (status == KinodynamicAstar2D::NO_PATH) {
      cout << "[kino replan]: Can't find path!! in retry." << endl;
      return false;
    } else {
      cout << "[kino replan]: retry search success. -------------retry--------" << endl;
    }

  } else {
    cout << "[kino replan]: kinodynamic search success. -------------init--------" << endl;
  }

  const auto visitedNodes = kino_path_finder_->getVisitedNodes();
  auto& visited = plan_data_.visited_nodes;
  visited.clear();
  visited.reserve(visitedNodes.size());
  for (const auto* node : visitedNodes) {
    if (only2D_)
      visited.emplace_back(node->state(0), node->state(1), start_pt(2));
    else
      visited.emplace_back(node->state.head(3));
  }
  plan_data_.search_tree = kino_path_finder_->getSearchTree();
  double delta_t_geo = 0.1;
  plan_data_.kino_path_ = kino_path_finder_->getKinoTraj(delta_t_geo);
  if (plan_data_.kino_path_.size() < 2 || !std::isfinite(delta_t_geo) || delta_t_geo <= 0)
    return false;
  for (size_t i = 1; i < plan_data_.kino_path_.size(); ++i) {
      double dist = (plan_data_.kino_path_[i] - plan_data_.kino_path_[i - 1]).norm();
      if (dist >  (pp_.max_vel_ * delta_t_geo * 5)) {
          ROS_ERROR("Abnormal jump detected in kino_path at index %lu: distance %.3f exceeds threshold %.3f",
                    i, dist, pp_.max_vel_ * delta_t_geo * 5);
          return false;
      }
  }


  // plan_data_.jps_path_ =  kino_path_finder_->getJpsPath();
  t_search = (ros::Time::now() - t1).toSec();
  t1                    = ros::Time::now(); //更新当前时间
  // 按原始搜索时长等间隔采样，保留视野边界处的实际速度和加速度。
  if (!(pp_.max_vel_ > 0 && pp_.ctrl_pt_dist > 0)) return false;
  double ts = pp_.ctrl_pt_dist / pp_.max_vel_;
  if (!std::isfinite(ts) || ts <= 0) return false;
  vector<Eigen::Vector3d> point_set, start_end_derivatives;
  kino_path_finder_->getSamples(ts, point_set, start_end_derivatives);

  // 用拟合的方法，通过SamplePoints来生成控制点
  // 这里是限制了起点和终点的位置、速度和加速度
  if (point_set.size() < 2 || start_end_derivatives.size() != 4 ||
      !std::isfinite(ts) || ts <= 0) return false;
  Eigen::MatrixXd ctrl_pts;
  NonUniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);
  if (ctrl_pts.rows() < 4 || !ctrl_pts.allFinite()) return false;
  if (save_info_) {
    NonUniformBspline init(ctrl_pts, 3, ts);
    saveBsplineInfo(init, "init");
    saveGeoPathInfo(plan_data_.kino_path_, "geo", delta_t_geo);
    savePointsToFile(point_set, src_file + "path_sample.txt");

    // The unconstrained fit is only a comparison for the trajectory dump.
    // Both fits start at the original control points.
    auto comparison = bspline_optimizers_[0]->BsplineOptimizeTraj(
        ctrl_pts, ts, BsplineOptimizer::NORMAL_PHASE, only2D_ ? 4 : 1, 1);
    NonUniformBspline opt(comparison, 3, ts);
    saveBsplineInfo(opt, "opt");
  }

  // Constrain control-point headings in two stages, then refine visibility.
  const int normal = BsplineOptimizer::NORMAL_PHASE;
  auto constrained = bspline_optimizers_[4]->BsplineOptimizeTraj(
      ctrl_pts, ts, normal | BsplineOptimizer::CTRLPTYAW, 4, 1);
  if (save_info_) {
    NonUniformBspline mid(constrained, 3, ts);
    saveBsplineInfo(mid, "mid");
  }
  int fix_num_start, fix_num_end;
  bspline_optimizers_[4]->checkFixInterval(fix_num_start, fix_num_end);
  fix_num_start = std::clamp(fix_num_start, 6, 9);
  fix_num_end = status == KinodynamicAstar2D::REACH_END ? std::clamp(fix_num_end, 6, 9) : -1;
  ctrl_pts = bspline_optimizers_[5]->BsplineOptimizeTraj(
      constrained, ts, normal | BsplineOptimizer::CTRLPTYAWS2, 1, 1, fix_num_start, fix_num_end, 0);
  local_data_.position_traj_tmp_.setUniformBspline(ctrl_pts, 3, ts);
  if (save_info_) saveBsplineInfo(local_data_.position_traj_tmp_, "yaw_constr");

  ctrl_pts = bspline_optimizers_[3]->BsplineOptimizeTraj(
      ctrl_pts, ts, normal | BsplineOptimizer::PERCEPTION, 1, 1, -1, -1, 0);
  NonUniformBspline pos(ctrl_pts, 3, ts);
  plan_data_.block_pts_ = bspline_optimizers_[3]->getPerceptionInfo();
  plan_data_.block_pts_[3] = pos.evaluateDeBoorT(plan_data_.block_pts_[3](0));
  if (save_info_) saveBsplineInfo(pos, "perception");

  t_opt = (ros::Time::now() - t1).toSec();
  // iterative time adjustment
  t1                    = ros::Time::now();
  double to = pos.getTimeSum();
  pos.setPhysicalLimits(1.05 * pp_.max_vel_, 1.1 * pp_.max_acc_); // 这里要加上一个尺度因子
  bool feasible = pos.checkFeasibility(false);

  int iter_num = 0;
  while (!feasible && ros::ok()) {

    feasible = pos.reallocateTime();

    if (++iter_num >= 3) break;
  }
  if(save_info_) { saveBsplineInfo(pos, "reall", false); }
  // pos.checkFeasibility(true);
  // cout << "[Main]: iter num: " << iter_num << endl;
  // pos.getTimeSpan(tm, tmp);
  // std::cout << "BSpline traj points After Time Reallocate: ------------" << std::endl; 
  // for (double t = tm; t <= tmp; t += (tmp - tm)/100) {
  //   Eigen::Vector3d pt = pos.evaluateDeBoor(t);
  //   std::cout << pt.transpose() << std::endl;
  // }


  // // 打印car当前的速度和bspline上规划出来的速度
  // {
  //   // 1. 获取car当前速度（假设有成员变量 current_vel_ 或通过 odom 获得）
  //   Eigen::Vector3d car_vel = start_vel; // 或者通过订阅的odom消息获得
  //   Eigen::Vector3d bspline_vel1 = pos.getDerivative().evaluateDeBoorT(0.0);
  //   Eigen::Vector3d bspline_vel2 = pos.getDerivative().evaluateDeBoorT(0.2);
  //   Eigen::Vector3d bspline_vel3 = pos.getDerivative().evaluateDeBoorT(0.4);
  //   // 3. 打印
  //   std::cout << "[Car] current velocity: " << car_vel.norm() << std::endl;
  //   std::cout << "[Bspline] planned velocity: " << bspline_vel1.norm() << ", "
  //             << bspline_vel2.norm() << ", " << bspline_vel3.norm() << std::endl;
  // }

  double tn = pos.getTimeSum();
  if (pp_.dynamic_) {
    // Smoothing and retiming can move a crossing into the obstacle's
    // arrival window. Check the actual published times, including the end.
    if (!(tn > 0.) || !std::isfinite(tn)) return false;
    const double clearance = std::max(.15, kino_path_finder_->obstacleClearance());
    for (double t = 0.; t < tn; t += .02)
      if (!hasTrajectoryClearance(pos.evaluateDeBoorT(t), t, clearance)) return false;
    if (!hasTrajectoryClearance(pos.evaluateDeBoorT(tn), tn, clearance)) return false;
  }

  cout << "[kino replan]: Reallocate ratio: " << tn / to << endl;
  if (tn / to > 3.0) ROS_ERROR("reallocate error.");

  t_adjust = (ros::Time::now() - t1).toSec();
  double t_total_e = (ros::Time::now() - local_data_.start_time_).toSec();
  // save planned results

  local_data_.position_traj_ = pos;
  local_data_.partial_ = status == KinodynamicAstar2D::REACH_HORIZON;

  double t_total = t_search + t_opt + t_adjust;
  cout << "[kino replan]: total time [ms]: " << t_total_e * 1000 << ", topo: " << t_topo * 1000 << ", search: " << t_search * 1000 << ", optimize: " << t_opt * 1000
       << ", adjust time:" << t_adjust * 1000 << endl;
  pp_.time_search_   = t_search;
  pp_.time_optimize_ = t_opt;
  pp_.time_adjust_   = t_adjust;

  updateTrajInfo();

  return true;
}

// !SECTION

// SECTION topological replanning

bool FastPlannerManager::planGlobalTraj(const Eigen::Vector3d& start_pos) {
  plan_data_.clearTopoPaths();

  // generate global reference trajectory

  vector<Eigen::Vector3d> points = plan_data_.global_waypoints_;
  if (points.size() == 0) std::cout << "no global waypoints!" << std::endl;

  points.insert(points.begin(), start_pos); //把start_pos放到points的第一个

  // insert intermediate points if too far
  vector<Eigen::Vector3d> inter_points;
  const double            dist_thresh = 4.0;

  for (int i = 0; i < points.size() - 1; ++i) {
    inter_points.push_back(points.at(i));
    double dist = (points.at(i + 1) - points.at(i)).norm();

    if (dist > dist_thresh) {
      int id_num = floor(dist / dist_thresh) + 1;

      for (int j = 1; j < id_num; ++j) {
        Eigen::Vector3d inter_pt =
            points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
        inter_points.push_back(inter_pt);
      }
    }
  }

  inter_points.push_back(points.back());
  if (inter_points.size() == 2) {
    Eigen::Vector3d mid = (inter_points[0] + inter_points[1]) * 0.5;
    inter_points.insert(inter_points.begin() + 1, mid);
  }

  // write position matrix
  int             pt_num = inter_points.size();
  Eigen::MatrixXd pos(pt_num, 3);
  for (int i = 0; i < pt_num; ++i) pos.row(i) = inter_points[i];

  Eigen::Vector3d zero(0, 0, 0);
  Eigen::VectorXd time(pt_num - 1);
  for (int i = 0; i < pt_num - 1; ++i) {
    time(i) = (pos.row(i + 1) - pos.row(i)).norm() / (pp_.max_vel_);
  }

  time(0) *= 2.0;
  time(0) = max(1.0, time(0));
  time(time.rows() - 1) *= 2.0;
  time(time.rows() - 1) = max(1.0, time(time.rows() - 1));

  PolynomialTraj gl_traj = minSnapTraj(pos, zero, zero, zero, zero, time);

  auto time_now = ros::Time::now();
  global_data_.setGlobalTraj(gl_traj, time_now);

  // truncate a local trajectory

  double            dt, duration;
  Eigen::MatrixXd   ctrl_pts = reparamLocalTraj(0.0, dt, duration);
  NonUniformBspline bspline(ctrl_pts, 3, dt);

  global_data_.setLocalTraj(bspline, 0.0, duration, 0.0);
  local_data_.position_traj_ = bspline;
  local_data_.start_time_    = time_now;
  ROS_INFO("global trajectory generated.");

  updateTrajInfo();

  return true;
}

bool FastPlannerManager::topoReplan(bool collide) {
  ros::Time t1, t2;

  /* truncate a new local segment for replanning */
  ros::Time time_now = ros::Time::now();
  double    t_now    = (time_now - global_data_.global_start_time_).toSec();
  double    local_traj_dt, local_traj_duration;
  double    time_inc = 0.0;

  Eigen::MatrixXd   ctrl_pts = reparamLocalTraj(t_now, local_traj_dt, local_traj_duration);
  NonUniformBspline init_traj(ctrl_pts, 3, local_traj_dt);
  local_data_.start_time_ = time_now;

  if (!collide) {  // simply truncate the segment and do nothing
    refineTraj(init_traj, time_inc);
    local_data_.position_traj_ = init_traj;
    global_data_.setLocalTraj(init_traj, t_now, local_traj_duration + time_inc + t_now, time_inc);

  } else {
    plan_data_.initial_local_segment_ = init_traj;
    vector<Eigen::Vector3d> colli_start, colli_end, start_pts, end_pts;//其实这个碰撞点非常靠近障碍物了吧
    findCollisionRange(colli_start, colli_end, start_pts, end_pts);

    if (colli_start.empty() || colli_start.size() != colli_end.size() ||
        start_pts.empty() || end_pts.empty()) {
      ROS_WARN("No bounded collision range to replan.");
      return false;

    } else {
      NonUniformBspline best_traj;

      // local segment is in collision, call topological replanning
      /* search topological distinctive paths */
      ROS_INFO("[Topo]: ---------");
      plan_data_.clearTopoPaths();
      list<GraphNode::Ptr>            graph;
      vector<vector<Eigen::Vector3d>> raw_paths, filtered_paths, select_paths;
      topo_prm_->findTopoPaths(colli_start.front(), colli_end.back(), start_pts, end_pts, graph,
                               raw_paths, filtered_paths, select_paths);

      if (select_paths.size() == 0) {
        ROS_WARN("No path.");
        return false;
      }
      plan_data_.addTopoPaths(graph, raw_paths, filtered_paths, select_paths);

      /* optimize trajectory using different topo paths */
      ROS_INFO("[Optimize]: ---------");
      t1 = ros::Time::now();

      plan_data_.topo_traj_pos1_.resize(select_paths.size());
      plan_data_.topo_traj_pos2_.resize(select_paths.size());
      vector<thread> optimize_threads;
      for (int i = 0; i < select_paths.size(); ++i) {
        optimize_threads.emplace_back(&FastPlannerManager::optimizeTopoBspline, this, t_now,
                                      local_traj_duration, select_paths[i], i);
        // optimizeTopoBspline(t_now, local_traj_duration,
        // select_paths[i], origin_len, i);
      }
      for (int i = 0; i < select_paths.size(); ++i) optimize_threads[i].join();

      double t_opt = (ros::Time::now() - t1).toSec();
      cout << "[planner]: optimization time: " << t_opt << endl;
      selectBestTraj(best_traj);
      refineTraj(best_traj, time_inc);

      local_data_.position_traj_ = best_traj;
      global_data_.setLocalTraj(local_data_.position_traj_, t_now,
                                local_traj_duration + time_inc + t_now, time_inc);
    }
  }
  updateTrajInfo();
  return true;
}

void FastPlannerManager::selectBestTraj(NonUniformBspline& traj) {
  // sort by jerk
  vector<NonUniformBspline>& trajs = plan_data_.topo_traj_pos2_;
  sort(trajs.begin(), trajs.end(),
       [&](NonUniformBspline& tj1, NonUniformBspline& tj2) { return tj1.getJerk() < tj2.getJerk(); });
  traj = trajs[0];
}

void FastPlannerManager::refineTraj(NonUniformBspline& best_traj, double& time_inc) {
  ros::Time t1 = ros::Time::now();
  time_inc     = 0.0;
  double    dt, t_inc;
  const int max_iter = 1;

  // int cost_function = BsplineOptimizer::NORMAL_PHASE | BsplineOptimizer::VISIBILITY;
  Eigen::MatrixXd ctrl_pts      = best_traj.getControlPoint();
  int             cost_function = BsplineOptimizer::NORMAL_PHASE;

  best_traj.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_);
  double ratio = best_traj.checkRatio();
  std::cout << "ratio: " << ratio << std::endl;
  reparamBspline(best_traj, ratio, ctrl_pts, dt, t_inc);
  time_inc += t_inc;

  ctrl_pts  = bspline_optimizers_[0]->BsplineOptimizeTraj(ctrl_pts, dt, cost_function, 1, 1);
  best_traj = NonUniformBspline(ctrl_pts, 3, dt);
  ROS_WARN_STREAM("[Refine]: cost " << (ros::Time::now() - t1).toSec()
                                    << " seconds, time change is: " << time_inc);
}


void FastPlannerManager::reparamBspline(NonUniformBspline& bspline, double ratio,
                                        Eigen::MatrixXd& ctrl_pts, double& dt, double& time_inc) {
  int    prev_num    = bspline.getControlPoint().rows();
  double time_origin = bspline.getTimeSum();
  int    seg_num     = bspline.getControlPoint().rows() - 3;
  // double length = bspline.getLength(0.1);
  // int seg_num = ceil(length / pp_.ctrl_pt_dist);

  ratio = min(1.01, ratio);
  bspline.lengthenTime(ratio);
  double duration = bspline.getTimeSum();
  dt              = duration / double(seg_num);
  time_inc        = duration - time_origin;

  vector<Eigen::Vector3d> point_set;
  for (double time = 0.0; time <= duration + 1e-4; time += dt) {
    point_set.push_back(bspline.evaluateDeBoorT(time));
  }
  NonUniformBspline::parameterizeToBspline(dt, point_set, plan_data_.local_start_end_derivative_,
                                           ctrl_pts);
  // ROS_WARN("prev: %d, new: %d", prev_num, ctrl_pts.rows());
}

void FastPlannerManager::optimizeTopoBspline(double start_t, double duration,
                                             vector<Eigen::Vector3d> guide_path, int traj_id) {
  ros::Time t1;
  double    tm1, tm2, tm3;

  t1 = ros::Time::now();

  // parameterize B-spline according to the length of guide path
  int             seg_num = topo_prm_->pathLength(guide_path) / pp_.ctrl_pt_dist;
  Eigen::MatrixXd ctrl_pts;
  double          dt;

  ctrl_pts = reparamLocalTraj(start_t, duration, seg_num, dt);
  // std::cout << "ctrl pt num: " << ctrl_pts.rows() << std::endl;

  // discretize the guide path and align it with B-spline control points
  vector<Eigen::Vector3d> guide_pt;
  guide_pt = topo_prm_->pathToGuidePts(guide_path, int(ctrl_pts.rows()) - 2);

  guide_pt.pop_back();
  guide_pt.pop_back();
  guide_pt.erase(guide_pt.begin(), guide_pt.begin() + 2);

  // std::cout << "guide pt num: " << guide_pt.size() << std::endl;
  if (guide_pt.size() != int(ctrl_pts.rows()) - 6) ROS_WARN("what guide");

  tm1 = (ros::Time::now() - t1).toSec();
  t1  = ros::Time::now();

  // first phase, path-guided optimization

  bspline_optimizers_[traj_id]->setGuidePath(guide_pt);
  Eigen::MatrixXd opt_ctrl_pts1 = bspline_optimizers_[traj_id]->BsplineOptimizeTraj(
      ctrl_pts, dt, BsplineOptimizer::GUIDE_PHASE, 0, 1);

  plan_data_.topo_traj_pos1_[traj_id] = NonUniformBspline(opt_ctrl_pts1, 3, dt);

  tm2 = (ros::Time::now() - t1).toSec();
  t1  = ros::Time::now();

  // second phase, normal optimization

  Eigen::MatrixXd opt_ctrl_pts2 = bspline_optimizers_[traj_id]->BsplineOptimizeTraj(
      opt_ctrl_pts1, dt, BsplineOptimizer::NORMAL_PHASE, 1, 1);

  plan_data_.topo_traj_pos2_[traj_id] = NonUniformBspline(opt_ctrl_pts2, 3, dt);

  tm3 = (ros::Time::now() - t1).toSec();
  ROS_INFO("optimization %d cost %lf, %lf, %lf seconds.", traj_id, tm1, tm2, tm3);
}

Eigen::MatrixXd FastPlannerManager::reparamLocalTraj(double start_t, double& dt, double& duration) {
  /* get the sample points local traj within radius */

  vector<Eigen::Vector3d> point_set;
  vector<Eigen::Vector3d> start_end_derivative;

  global_data_.getTrajByRadius(start_t, pp_.local_traj_len_, pp_.ctrl_pt_dist, point_set,
                               start_end_derivative, dt, duration);

  /* parameterization of B-spline */

  Eigen::MatrixXd ctrl_pts;
  NonUniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
  plan_data_.local_start_end_derivative_ = start_end_derivative;
  // cout << "ctrl pts:" << ctrl_pts.rows() << endl;

  return ctrl_pts;
}

Eigen::MatrixXd FastPlannerManager::reparamLocalTraj(double start_t, double duration, int seg_num,
                                                     double& dt) {
  vector<Eigen::Vector3d> point_set;
  vector<Eigen::Vector3d> start_end_derivative;

  global_data_.getTrajByDuration(start_t, duration, seg_num, point_set, start_end_derivative, dt);
  plan_data_.local_start_end_derivative_ = start_end_derivative;

  /* parameterization of B-spline */
  Eigen::MatrixXd ctrl_pts;
  NonUniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
  // cout << "ctrl pts:" << ctrl_pts.rows() << endl;

  return ctrl_pts;
}

void FastPlannerManager::findCollisionRange(vector<Eigen::Vector3d>& colli_start,
                                            vector<Eigen::Vector3d>& colli_end,
                                            vector<Eigen::Vector3d>& start_pts,
                                            vector<Eigen::Vector3d>& end_pts) {
  bool               last_safe = true, safe;
  double             t_m, t_mp;
  NonUniformBspline* initial_traj = &plan_data_.initial_local_segment_;
  initial_traj->getTimeSpan(t_m, t_mp);

  /* find range of collision */
  // t_s记录了碰撞开始的时间，t_e记录了碰撞结束的时间。这两个时间都不碰撞
  double t_s = -1.0, t_e = t_mp;
  for (double tc = t_m; tc <= t_mp + 1e-4; tc += 0.05) {

    Eigen::Vector3d ptc = initial_traj->evaluateDeBoor(tc);
    safe = edt_environment_->evaluateCoarseEDT(ptc, -1.0) < topo_prm_->clearance_ ? false : true;

    if (last_safe && !safe) {
      colli_start.push_back(initial_traj->evaluateDeBoor(tc - 0.05));
      if (t_s < 0.0) t_s = tc - 0.05;
    } else if (!last_safe && safe) {
      colli_end.push_back(ptc);
      t_e = tc;
    }

    last_safe = safe;
  }
  //没有碰撞
  if (colli_start.size() == 0) return;
  //进入碰撞但是一只没有出碰撞
  if (colli_start.size() != colli_end.size()) return;

  /* find start and end safe segment */
  double dt = initial_traj->getInterval();
  if (!(dt > 0.) || !std::isfinite(dt)) return;
  auto sample = [&](double a, double b, vector<Eigen::Vector3d>& points) {
    if (b < a) return;
    const int intervals = std::ceil((b - a) / dt);
    for (int i = 0; i < intervals; ++i)
      points.push_back(initial_traj->evaluateDeBoor(a + (b - a) * i / intervals));
    points.push_back(initial_traj->evaluateDeBoor(b));
  };
  sample(t_m, t_s, start_pts);
  sample(std::min(t_e, t_mp), t_mp, end_pts);
}

// !SECTION
// 将当前计算出来的路径结果更新local_data_
// 具体地、更新轨迹、速度、加速度、起点、时间周期和轨迹编号
void FastPlannerManager::updateTrajInfo() {
  local_data_.velocity_traj_     = local_data_.position_traj_.getDerivative();
  local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
  local_data_.start_pos_         = local_data_.position_traj_.evaluateDeBoorT(0.0);
  local_data_.duration_          = local_data_.position_traj_.getTimeSum();//整一条轨迹的耗时？
  local_data_.traj_id_ += 1;
}


// 按照时间dt_yaw对已经优化的B样条轨迹进行采样，然后通过两个点来计算yaw的方向
// 这一部分之前看漏了，以为是像traj一样，计算初末状态和中间的yaw值，然后来拟合一条B样条曲线
// 现在看来是只计算初末状态，然后中间值都是0，来拟合
// 在优化阶段，用中间的yaw当作waypoints来引导
// 这么做的目的是防止smooth项来yaw角全部拉平
void FastPlannerManager::planYaw(const Eigen::Vector3d& start_yaw, const Eigen::Vector3d& end_yaw_traj) {
  // ROS_INFO("plan yaw");
  auto t1 = ros::Time::now();
  // calculate waypoints of heading
  auto&  pos      = local_data_.position_traj_;
  double duration = pos.getTimeSum();

  double dt_yaw  = 0.3;
  int    seg_num = ceil(duration / dt_yaw);
  dt_yaw         = duration / seg_num;

  double            forward_t = 2.0;
  if(only2D_)       forward_t = 0.5;
  double                  last_yaw  = Mod2Pi(start_yaw(0));
  // if(abs(last_yaw - start_yaw(0)) > 1e-5) cout << "start_yaw(0)调整，yaw的规划是不是出错？" << std::endl;
  double                  last_yaw_record = last_yaw;
  vector<Eigen::Vector3d> waypts;
  vector<int>             waypt_idx;

  // seg_num -> seg_num - 1 points for constraint excluding the boundary states
  // 两个pos才算一个waypt，waypt的数量就是seg_num
  for (int i = 0; i < seg_num; ++i) {
    double          tc = i * dt_yaw;
    Eigen::Vector3d pc = pos.evaluateDeBoorT(tc);
    double          tf = min(duration, tc + forward_t);
    Eigen::Vector3d pf = pos.evaluateDeBoorT(tf);//pc和pf是两个路径点
    Eigen::Vector3d pd = pf - pc;

    // 等待时保持上一航向，起步前使用车辆初始航向。
    Eigen::Vector3d waypt(last_yaw_record, 0.0, 0.0);
    if (pd.norm() > 1e-6) {
      waypt(0) = atan2(pd(1), pd(0));
      calcNextYaw(last_yaw, waypt(0));
      if((waypt(0) - last_yaw_record) < -1.5 * M_PI) waypt(0) += 2*M_PI;
      else if((waypt(0) - last_yaw_record) > 1.5 * M_PI) waypt(0) -= 2*M_PI;
      last_yaw_record = waypt(0);
    }
    // std::cout << "yaw: " << waypt(0) << std::endl;
    waypts.push_back(waypt);
    waypt_idx.push_back(i);
  }

  // calculate initial control points with boundary state constraints
  // 计算初始和终止状态的控制点,yaw是控制点
  Eigen::MatrixXd yaw(seg_num + 3, 1);
  yaw.setZero();

  Eigen::Matrix3d states2pts;
  states2pts << 1.0, -dt_yaw, (1 / 3.0) * dt_yaw * dt_yaw, 1.0, 0.0, -(1 / 6.0) * dt_yaw * dt_yaw, 1.0,
      dt_yaw, (1 / 3.0) * dt_yaw * dt_yaw;
  yaw.block(0, 0, 3, 1) = states2pts * Eigen::Vector3d(last_yaw, 0.0, 0.0);

  Eigen::Vector3d end_yaw = end_yaw_traj;
  if (local_data_.partial_) {
    const Eigen::Vector3d v = local_data_.velocity_traj_.evaluateDeBoorT(duration);
    end_yaw << (v.head<2>().norm() > 1e-6 ? atan2(v.y(), v.x()) : last_yaw_record), 0., 0.;
  }
  calcNextYaw(last_yaw, end_yaw(0));
  if((end_yaw(0) - last_yaw_record) < -1.5 * M_PI) end_yaw(0) += 2*M_PI;
  else if((end_yaw(0) - last_yaw_record) > 1.5 * M_PI) end_yaw(0) -= 2*M_PI;
  yaw.block(seg_num, 0, 3, 1) = states2pts * end_yaw;

  // std::cout << "yaw_dot_constraints: \n";
  // 这里是想还是按照均匀时间分布来对yaw角控制点加限制。
  // 但是现在换一种限制添加方式，用Hartley Judd算法.因为考虑到yaw的分布，其实并不是空间上均匀的吧
  std::vector<double> yaw_dot_constraints;  
  {
    double delta_t = duration / (seg_num + 3 - 1);
    for(double t = 0; t <= duration + 1e-5; t += delta_t)
    {
      yaw_dot_constraints.push_back(local_data_.velocity_traj_.evaluateDeBoorT(t).norm() * tan(60 / 57.3) / 0.6);
      // yaw_dot_constraints.push_back(std::numeric_limits<double>::max());
      // std::cout << yaw_dot_constraints.back() << std::endl;
    }
  }
  if (save_info_) {
    std::vector<double> yaw_dot_desire_curve;
    auto vel = local_data_.position_traj_.getDerivative();
    const double t_duration = vel.getTimeSum();
    for (double t = 0; t < t_duration + 1e-5; t += 0.05)
      yaw_dot_desire_curve.push_back(vel.evaluateDeBoorT(t).norm() * tan(60 / 57.3) / 0.6);
    saveVectorToFile(yaw_dot_desire_curve, 0.05, src_file + "angle_vel_constr.txt");
  }

  // Keep the smooth fit as a fallback if the rate-constrained solve fails.
  const int cost = BsplineOptimizer::SMOOTHNESS | BsplineOptimizer::WAYPOINTS;
  bspline_optimizers_[1]->setWaypoints(waypts, waypt_idx);
  auto smooth = bspline_optimizers_[1]->BsplineOptimizeTraj(yaw, dt_yaw, cost, only2D_ ? 4 : 1, 1);
  bspline_optimizers_[2]->setWaypoints(waypts, waypt_idx);
  bspline_optimizers_[2]->setYawDotConstrains(yaw_dot_constraints);
  auto constrained = bspline_optimizers_[2]->BsplineOptimizeTraj(
      yaw, dt_yaw, cost | BsplineOptimizer::FEASIBILITYYaw, 1, 1);
  if (save_info_) {
    NonUniformBspline opt2(constrained, 3, dt_yaw), opt1(smooth, 3, dt_yaw);
    saveYawBsplineInfo(opt2, "opt2");
    saveYawBsplineInfo(opt1, "opt1");
  }
  const auto& selected = bspline_optimizers_[2]->getFlag() ? constrained : smooth;
  local_data_.yaw_traj_.setUniformBspline(selected, 3, dt_yaw);
  local_data_.yawdot_traj_ = local_data_.yaw_traj_.getDerivative();
  local_data_.yawdotdot_traj_ = local_data_.yawdot_traj_.getDerivative();

  vector<double> path_yaw;
  for (int i = 0; i < waypts.size(); ++i) path_yaw.push_back(waypts[i][0]);
  plan_data_.path_yaw_    = path_yaw;
  plan_data_.dt_yaw_      = dt_yaw;
  plan_data_.dt_yaw_path_ = dt_yaw;

}

// 将所有的yaw角卡在初始yaw+[-pi, pi]范围内。防止环绕引起的跳变
void FastPlannerManager::calcNextYaw(const double& last_yaw, double& yaw) {
  // round yaw to [-PI, PI]

  double round_last = last_yaw;

  while (round_last < -M_PI) {
    round_last += 2 * M_PI;
  }
  while (round_last > M_PI) {
    round_last -= 2 * M_PI;
  }

  double diff = yaw - round_last;

  if (fabs(diff) <= M_PI) {
    yaw = last_yaw + diff;
  } else if (diff > M_PI) {
    yaw = last_yaw + diff - 2 * M_PI;
  } else if (diff < -M_PI) {
    yaw = last_yaw + diff + 2 * M_PI;
  }
}

void FastPlannerManager::saveBsplineInfo(NonUniformBspline& bspline, 
                                         const string& feature, bool isUniform)
{
  NonUniformBspline bspline_vel = bspline.getDerivative();
  NonUniformBspline bspline_acc = bspline_vel.getDerivative();
  const double duration = bspline.getTimeSum();
  const int seg_num = std::max(1, int(std::floor(duration / .05)));
  const double delta_t = duration / seg_num;
  std::vector<Eigen::Vector3d> vecPath(seg_num + 1);
  std::vector<Eigen::Vector3d> vecVel(seg_num + 1), vecAcc(seg_num + 1);
  // Compute every column on the same grid. A second floating-point loop
  // for curvature could add an extra sample after the last velocity.
  std::vector<double> vecCurv(seg_num + 1), vecW(seg_num + 1);
  for(int i = 0; i <= seg_num; ++i)
  {
    const double t = i == seg_num ? duration : i * delta_t;
    vecPath[i] = bspline.evaluateDeBoorT(t);
    vecVel[i]  = bspline_vel.evaluateDeBoorT(t);
    vecAcc[i]  = bspline_acc.evaluateDeBoorT(t);
    const double speed = vecVel[i].norm();
    if (speed > .1) {
      vecCurv[i] = vecVel[i].cross(vecAcc[i]).norm() / (speed * speed * speed);
      vecW[i] = vecCurv[i] * speed;
    }
  }
  Eigen::MatrixXd ctrl_pts = bspline.getControlPoint();
  std::vector<Eigen::Vector3d> ctrl_pts_vec = matrixToVectors(ctrl_pts);
  string file_path = src_file + "path_" + feature + ".txt";
  string file_vel  = src_file + "vel_" + feature + ".txt";
  string file_acc  = src_file + "acc_" + feature + ".txt";
  string file_ctrl = src_file + "path_ctrl_" + feature + ".txt";
  string file_curv = src_file + "curv_" + feature + ".txt";
  string file_w    = src_file + "w_" + feature + ".txt";
  savePointsToFile(vecPath, file_path);
  savePointsToFile(ctrl_pts_vec, file_ctrl);

  saveVector3dToFile(vecVel, delta_t, file_vel);
  saveVector3dToFile(vecAcc, delta_t, file_acc);
  saveVectorToFile(vecCurv, delta_t, file_curv);
  saveVectorToFile(vecW,    delta_t, file_w);

  string file_ctrl_yaw       = src_file + "ctrlYaw_" + feature + ".txt";
  string file_ctrl_yaw_dot   = src_file + "ctrlYawDot_" + feature + ".txt";
  string file_ctrl_yaw_const = src_file + "ctrlYawConstr_" + feature + ".txt";
  vector<double> yaw_angle, yaw_angle_vel, yaw_angle_vel_constraints;
  if(isUniform)
  {
    calCtrlPtAngleAndVel(yaw_angle, yaw_angle_vel, yaw_angle_vel_constraints, ctrl_pts, bspline.getInterval());
    saveVectorToFile(yaw_angle,       bspline.getInterval(), file_ctrl_yaw);
    saveVectorToFile(yaw_angle_vel,   bspline.getInterval(), file_ctrl_yaw_dot);
    saveVectorToFile(yaw_angle_vel_constraints, bspline.getInterval(), file_ctrl_yaw_const);
  }
}

void FastPlannerManager::saveYawBsplineInfo(NonUniformBspline& bspline, 
                                            const string& feature, bool isUniform)
{
  NonUniformBspline bspline_vel = bspline.getDerivative();
  const double duration = bspline.getTimeSum();
  const int seg_num = std::max(1, int(std::floor(duration / .05)));
  const double delta_t = duration / seg_num;
  std::vector<double> vecAngle(seg_num + 1), vecAngleVel(seg_num + 1);
  for(int i = 0; i <= seg_num; ++i)
  {
    const double t = i == seg_num ? duration : i * delta_t;
    vecAngle[i] = bspline.evaluateDeBoorT(t)(0);
    vecAngleVel[i] = bspline_vel.evaluateDeBoorT(t)(0);
  }

  string file_angle      = src_file + "angle_" + feature + ".txt";
  string file_angle_vel  = src_file + "angle_vel_" + feature + ".txt";

  saveVectorToFile(vecAngle,  delta_t, file_angle);
  saveVectorToFile(vecAngleVel,  delta_t, file_angle_vel);
}

void FastPlannerManager::saveGeoPathInfo(const vector<Eigen::Vector3d> & path, 
                                         const string & feature, const double & delta_t)
{
  string file_path = src_file + "path_" + feature + ".txt";
  string file_vel  = src_file +  "vel_" + feature + ".txt";
  string file_curv = src_file + "curv_" + feature + ".txt";
  savePointsToFile(path, file_path);
  saveVector3dToFile(calVelFromGeoPath(path, delta_t), delta_t, file_vel);
  saveVectorToFile(calculateCurvature(path), delta_t, file_curv);
}

void FastPlannerManager::topoUpdate(std::vector<Eigen::Vector3d>& start_change)
{
  topo_prm_->setStartChange(start_change);
  topo_prm_->preprocess();
}

}  // namespace fast_planner

void calCtrlPtAngleAndVel(vector<double>& yaw_angle, vector<double>& yaw_angle_vel, 
                          vector<double>& yaw_angle_vel_constraints,
                          const Eigen::MatrixXd& ctrl_pts, const double & ts)
{
  yaw_angle.clear();
  yaw_angle_vel.clear();
  yaw_angle_vel_constraints.clear();
  for(int i = 0; i < ctrl_pts.rows() - 2; ++i)
  {
    const Eigen::Vector3d vec0 = ctrl_pts.row(i + 1) - ctrl_pts.row(i);
    const Eigen::Vector3d vec1 = ctrl_pts.row(i + 2) - ctrl_pts.row(i + 1);
    // Preserve the unsigned turn angle. Repeated control points at a stop
    // have no heading change to report.
    const double turn = vec0.squaredNorm() > 0. && vec1.squaredNorm() > 0.
        ? std::atan2(vec0.cross(vec1).norm(), vec0.dot(vec1)) : 0.;
    yaw_angle.push_back(std::atan2(vec0(1), vec0(0)));
    yaw_angle_vel.push_back(turn / ts);
    yaw_angle_vel_constraints.push_back(vec0.norm()/ts * tan(60 / 57.3) / 0.6);
  }
}
