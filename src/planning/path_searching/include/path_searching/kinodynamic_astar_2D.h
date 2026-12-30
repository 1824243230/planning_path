#pragma once

#include <path_searching/kinodynamic_astar.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_types.h>

namespace fast_planner {

class KinodynamicAstar2D {
 public:
  enum { REACH_HORIZON = 1, REACH_END = 2, NO_PATH = 3, NEAR_END = 4, ONE_SHOT_FAIL = 5 };

  void setParam(ros::NodeHandle& nh);
  void setEnvironment(const EDTEnvironment::Ptr& env) { edt_environment_ = env; }
  void init();
  void reset();
  // Velocities and initial acceleration are in the world frame. A first attempt
  // can continue the incoming control. A retry samples controls from t = 0.
  int search(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
             Eigen::Vector3d start_acc, double start_yaw,
             Eigen::Vector3d end_pt, Eigen::Vector3d end_vel, double end_yaw,
             bool init, bool dynamic = false,
             double time_start = -1.0, bool gen_search = true);

  // Samples include both endpoints. The returned step divides the actual
  // duration exactly, including when the final primitive is shorter than ts.
  std::vector<Eigen::Vector3d> getKinoTraj(double& delta_t);
  void getSamples(double& ts, std::vector<Eigen::Vector3d>& point_set,
                  std::vector<Eigen::Vector3d>& start_end_derivatives);
  void getDerivatives(std::vector<Eigen::Vector3d>& start_end_derivatives);
  std::vector<PathNodePtr> getVisitedNodes();
  std::vector<Eigen::Vector3d> getJpsPath() { return {}; }
  bool showSearchTree() const { return show_search_tree_; }
  void setGuidePath(const std::vector<Eigen::Vector3d>& path) { topo_path_ = path; }
  std::vector<Eigen::Vector4d> getSearchTree();
  double getSteerRadius() const { return steering_radius_; }
  double obstacleClearance() const { return obs_dis_; }
  using Ptr = std::shared_ptr<KinodynamicAstar2D>;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

 private:
  // Share PathNode storage with the 3-D planner. Only x, y, yaw, v are used.
  using State = Eigen::Matrix<double, 6, 1>;
  struct Segment {
    State start;
    double acceleration, steering, duration;
  };

  std::vector<PathNode> path_node_pool_;
  int use_node_num_ = 0;
  std::vector<Segment> trajectory_;
  double ground_height_ = 0.;
  EDTEnvironment::Ptr edt_environment_;
  Eigen::Vector3d origin_;
  bool dynamic_ = false;

  std::vector<Eigen::Vector3d> topo_path_;
  std::vector<double> topo_path_distance_;
  pcl::KdTreeFLANN<pcl::PointXY> guide_tree_;

  double max_tau_, init_max_tau_, max_vel_, max_acc_, w_time_, horizon_, lambda_heu_;
  double resolution_, yaw_resolution_, vel_resolution_, time_resolution_, expand_time_;
  double steering_radian_, wheel_base_, steering_radius_, shot_distance_, obs_dis_;
  double steering_penalty_, steering_change_penalty_, reversing_penalty_;
  int allocate_num_ = 0, check_num_, steering_angle_discrete_num_, acc_discrete_num_;
  bool reverse_enable_, show_search_tree_;

  void prepareGuide();
  double estimateHeuristic(const State& state, const State& goal) const;
  State propagate(const Segment& edge, double t) const;
  bool clear(const State& state, double time) const;
  int sampleCount(const Segment& edge) const;
  bool clearSamples(const Segment& edge, double time, int count, const State& end) const;
  bool feasible(const Segment& edge, double time, State* end = nullptr) const;
  bool connect(const PathNode& node, const State& goal, int direction,
               std::vector<Segment>& shot) const;
  void retrievePath(const PathNode& node, const std::vector<Segment>& shot);
};

}  // namespace fast_planner
