#include <algorithm>
#include <deque>
#include <car_msgs/CarCmd.h>
#include <plan_manage/trajectory_handover.h>
#include <std_msgs/Int64.h>
#include <std_msgs/String.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float64MultiArray.h>
#include <nodelet/nodelet.h>
#include <ros/ros.h>
#include <nodelet/nodelet.h>
#include <Eigen/Geometry>
#include "car_mpc.hpp"
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
double Mod2Pi(const double &x) {
    double v = fmod(x, 2 * M_PI);
      if (v < -M_PI) {
        v += 2.0 * M_PI;
    } else if (v > M_PI) {
        v -= 2.0 * M_PI;
    }
    return v;
}
//状态方程
Eigen::Vector4d diff(const Eigen::Vector4d& s,
                     const Eigen::Vector2d& input) {
    Eigen::Vector4d ds;
    double phi = s(2); // 航向角
    double v = input(0); // 输入的线速度
    double omega = input(1); // 输入的角速度
    // if(v < 0) omega = -omega;

    ds(0) = v * cos(phi);   // x方向的速度分量
    ds(1) = v * sin(phi);   // y方向的速度分量
    ds(2) = omega;          // 航向角的变化由角速度直接给出
    ds(3) = 0;              // 速度变化为0，因为线速度是直接输入的        
    return ds;
}

//用龙格库塔来算数值解
void step(Eigen::Vector4d& state, const Eigen::Vector2d& input, const double dt) {
  // Runge–Kutta
  Eigen::Vector4d k1 = diff(state, input);
  Eigen::Vector4d k2 = diff(state + k1 * dt / 2, input);
  Eigen::Vector4d k3 = diff(state + k2 * dt / 2, input);//////ERROR？？
  Eigen::Vector4d k4 = diff(state + k3 * dt, input);
  state = state + (k1 + k2 * 2 + k3 * 2 + k4) * dt / 6;
}
using std::vector;
using fast_planner::NonUniformBspline;
namespace car_mpc {
class Nodelet : public nodelet::Nodelet {
 private:
  std::shared_ptr<CarMpc> mpcPtr_;
  ros::Timer mpcplan_timer_;
  double dt_sim_ = 0.01;
  ros::Subscriber bspline_sub_, replan_sub_, new_sub_, odom_sub_;
  ros::Subscriber mpc_pause_sub_;
  bool research_ = false;
  fast_planner::TrajectoryHandover handover_;
  ros::Subscriber invalidate_sub_;
  ros::Publisher active_pub_, status_pub_;
  ros::Time odom_stamp_, last_stop_sample_, last_tick_;
  std::deque<nav_msgs::Odometry::ConstPtr> future_odom_;
  int stopped_count_ = 0;
  double brake_decel_, odom_timeout_, control_timeout_, max_acc_, steering_rate_;
  double tracking_error_, steering_ = 0.0;
  std::deque<std::pair<ros::Time, double>> issued_;
  std::string status_;
  int64_t active_id_ = 0;
  ros::Publisher  cmd_pub_;
  ros::Publisher  cmd_ros_pub_;
  ros::Publisher  get_new_traj_pub_, state_vel_pub_;

  nav_msgs::Odometry car_odom_;
  VectorX state_;  
  car_msgs::CarCmd cmd_;


  bool receive_traj_ = false;      //是不是收到了新的轨迹，如果收到了，那么就要设置新轨迹
  bool init_odom_ = false;         //是不是收到了odom，如果收到了，则可以开始mpc plan
  bool is_backward_ = false;      //是不是在倒车
  bool init_path_set_ = false;     //是不是已经将一条轨迹设置给了mpc planner，如果设置了，又没有新的轨迹进来，则不用重复设置
  bool mpc_ready_ = false;
  int get_new_traj = 0;
  vector<NonUniformBspline> traj_; //一条轨迹，里面有位置、速度、加速度、yaw、dotyaw、ddotyaw，都是B样条
  double traj_duration_;
  ros::Time start_time_;
  int traj_id_;
  double delta_max_;               //最大转向角度
  double wheel_base_;
  double vel_max_ = 0.5;
  double omega_max_ = 1.57;
  double dt_;
  double vel_odom_;
  double k_vel_ = 10.0, k_omega_ = 1.0;
  double kp_ = 0.02, kd_ = 0.0;
  double yaw_error_last_ = 0.0;

  bool arrive_goal = false;
  bool mpc_pause = false;              //刚开始的时候，是不会pause的；后面如果重置了robot pose，那么就要让mpc停止，直到新的轨迹进来后再继续
  bool Diff_Model = false;                

  vector<Eigen::Vector3d> traj_cmd_, traj_real_;

  // A stationary span is a commitment to wait. The planner must explicitly
  // release the vehicle with a new ID, even if the candidate extends past it.
  static double motionDuration(fast_planner::TimedTrajectory& plan) {
    auto points = plan.curves[0].getControlPoint();
    auto knots = plan.curves[0].getKnot();
    for (int i = 3; i < points.rows(); ++i) {
      if (knots[i + 1] <= knots[i]) continue;
      if ((points.middleRows(i - 3, 3).rowwise() - points.row(i)).norm() < 1e-8)
        return knots[i] - knots[3];
    }
    return plan.duration;
  }

  bool loadResearchLimits(ros::NodeHandle& nh) {
    auto positive = [&](const std::string& key, double& value) {
      return nh.getParam(key, value) && std::isfinite(value) && value > 0.0;
    };
    if (!positive("research/brake_decel", brake_decel_) ||
        !positive("research/odom_timeout_s", odom_timeout_) ||
        !positive("research/tracking_error", tracking_error_) ||
        !positive("research/control_timeout_s", control_timeout_) ||
        !positive("research/max_acc", max_acc_) || !positive("research/ddelta_max", steering_rate_) ||
        brake_decel_ > max_acc_) return false;
    for (auto pair : {std::make_pair("wheel_base", "wheel_base"), {"steering_deg", "delta_max"},
                      {"max_vel", "v_max"}, {"max_acc", "a_max"}, {"ddelta_max", "ddelta_max"}}) {
      double value;
      if (!positive(std::string("research/") + pair.first, value) ||
          value != nh.param(std::string("car_mpc/") + pair.second, 0.0)) return false;
    }
    return nh.param("research/steering_deg", 90.0) < 90.0;
  }

  bool track(fast_planner::TimedTrajectory& active, ros::Time now, car_msgs::CarCmd& command) {
    const double elapsed = active.elapsed(now);
    if (elapsed >= control_timeout_) return false;
    if (active.id != active_id_) {
      const double speed = active.curves[1].evaluateDeBoorT(elapsed).head(2).norm();
      const double yaw = active.curves[3].evaluateDeBoorT(elapsed)[0];
      if (!std::isfinite(speed) || !std::isfinite(yaw) || std::abs(speed - state_[3]) > 0.55 ||
          std::abs(Mod2Pi(yaw - state_[2])) > 0.6) return false;
      traj_duration_ = motionDuration(active);
      mpcPtr_->setBsplineTraj(active.curves);
      mpcPtr_->setTrajDuration(traj_duration_);
    }
    // Compare measured and expected positions at the same stamp throughout
    // the active segment, before acknowledging or continuing a handover.
    const double observed = std::max(0., active.elapsed(odom_stamp_));
    if (!mpcPtr_->withinTrackingBounds(state_, observed, tracking_error_)) return false;
    if (elapsed >= traj_duration_) return false;
    if (mpcPtr_->solveTracking(state_, observed, dt_sim_, steering_) != 1) return false;
    VectorX predicted;
    VectorU u;
    mpcPtr_->getPredictXU(0, predicted, u);
    if (!u.allFinite() || !predicted.allFinite()) return false;
    command.a = std::clamp(u[0], -max_acc_, max_acc_);
    command.delta = std::clamp(u[1], -delta_max_, delta_max_);
    return true;
  }

  struct SpeedReserve {
    double braking;
    double forward;
  };

  // A command may take a control period to reach the bicycle. Bound both
  // speed changes since the sample, without netting opposite commands.
  SpeedReserve speedReserve(ros::Time now, double age, double speed, bool fresh) {
    if (!issued_.empty() && now < issued_.back().first) issued_.clear();
    const double window = (fresh ? age : odom_timeout_) + dt_sim_;
    while (issued_.size() > 1 && (now - issued_[1].first).toSec() >= window)
      issued_.pop_front();
    if (!fresh) return {std::max(0.0, age) * max_acc_, 0.};
    double decel = 0., accel = 0.;
    for (const auto& entry : issued_) {
      if (speed * entry.second < 0.) decel = std::max(decel, std::abs(entry.second));
      accel = std::max(accel, entry.second);
    }
    return {decel * window, accel * window};
  }

  void researchTick(ros::Time now) {
    if (now < last_tick_) {
      pauseCallback(std_msgs::Empty());
    }
    last_tick_ = now;
    while (!future_odom_.empty() && future_odom_.front()->header.stamp <= now) {
      applyOdometry(future_odom_.front());
      future_odom_.pop_front();
    }
    car_msgs::CarCmd command;
    command.header.stamp = now;
    command.header.frame_id = "world";
    auto* active = handover_.current(now);
    const double age = (now - odom_stamp_).toSec();
    const bool fresh = init_odom_ && age >= 0.0 && age <= odom_timeout_;
    bool tracking = false;
    if (active && fresh) {
      try {
        tracking = track(*active, now, command);
      } catch (const std::exception& e) {
        NODELET_ERROR_STREAM("MPC failed: " << e.what());
      }
    }
    if (active && !tracking) handover_.invalidate(active->id);

    // Repeated timer callbacks for one odometry sample cannot confirm a stop.
    const double speed = init_odom_ ? state_[3] : 0.0;
    if (tracking || !fresh || std::abs(speed) > 0.02) {
      stopped_count_ = 0;
    } else if (odom_stamp_ > last_stop_sample_) {
      last_stop_sample_ = odom_stamp_;
      stopped_count_ = std::min(3, stopped_count_ + 1);
    }
    const auto reserve = speedReserve(now, age, speed, fresh);
    if (!tracking) {
      command.delta = 0.0;
      command.a = CarMpc::brakeAcceleration(speed, brake_decel_, dt_sim_, reserve.braking);
    } else {
      // Only a verified forward reference can release a negative stop residual.
      const bool restart = speed >= -.02 && speed < 0. && command.a > 0.;
      if (!restart && (speed * command.a < 0 || (speed == 0 && command.a < 0)))
        command.a = CarMpc::brakeAcceleration(speed, std::abs(command.a), dt_sim_,
                                              std::max(0.0, age) * max_acc_);
      // The simulator integrates CarCmd directly. Limit the actual acceleration
      // for one control period plus one period of command delivery delay.
      if (command.a > 0.) {
        const double headroom = std::max(0., vel_max_ - speed - reserve.forward - 1e-9);
        command.a = std::min(command.a, headroom / (2. * dt_sim_));
      }
    }
    const double step = steering_rate_ * dt_sim_;
    command.delta = std::clamp(command.delta, steering_ - step, steering_ + step);
    steering_ = command.delta;
    issued_.emplace_back(now, command.a);
    cmd_pub_.publish(command);
    // Acknowledge the first issued tracking command, once per ID. A
    // stationary prefix or a failed solve issues only the fallback brake.
    if (tracking && active->id != active_id_) {
      active_id_ = active->id;
      std_msgs::Int64 id;
      id.data = active_id_;
      active_pub_.publish(id);
    }
    geometry_msgs::Twist twist;
    twist.linear.x = std::clamp(speed + dt_sim_ * command.a, 0.0, vel_max_);
    twist.angular.z = twist.linear.x * std::tan(steering_) / wheel_base_;
    cmd_ros_pub_.publish(twist);

    const char* next = !fresh ? "UNVERIFIED_STOP" : tracking ? "TRACK" :
                       stopped_count_ == 3 ? "HOLD" : "BRAKE";
    if (status_ != next) {
      std_msgs::String msg;
      status_ = msg.data = next;
      status_pub_.publish(msg);
    }
  }

  void mpcplan_timer_callback(const ros::TimerEvent& event)
  {
    if (research_) {
      researchTick(ros::Time::now());
      return;
    }
    if(mpc_pause) return;
    if(!init_odom_) return;
    if(!init_path_set_ && receive_traj_)//如果还没有初始化路径，就初始化
    {
      if(traj_.empty()) return;
      mpcPtr_->setBsplineTraj(traj_);
      init_path_set_ = true;
      receive_traj_ = false;
      mpc_ready_ = true;
    }
    if(! mpc_ready_) return;
    // 开启mpc跟踪部分
    ros::Time time_now = ros::Time::now();
    double t_cur = (time_now - start_time_).toSec() + dt_ + 0.05;
    // // 这里不能直接用t_cur，而是需要每一次都校正。
    // double delta_t = 0.02;
    // int check_num = 10;
    // double min_dis = 100; double min_t = t_cur;
    // for(int i = -check_num; i <= check_num; ++i)
    // {
    //   double dis = (state_.head(2) - traj_[0].evaluateDeBoorT(t_cur + i * delta_t).head(2)).squaredNorm();
    //   if(dis < min_dis)
    //   {
    //     min_dis = dis;
    //     min_t = t_cur + i * delta_t;
    //   }
    // }
    // t_cur = min_t;

    // t_cur = min(t_cur, traj_duration_);
    // t_cur = max(t_cur, 0.00);
    
    // if (get_new_traj)
    // {
    //   get_new_traj = 0;
    //   std_msgs::Float64 msg;
    //   msg.data = 1.0;
    //   get_new_traj_pub_.publish(msg);

    //   std_msgs::Float64MultiArray init_vel_msg;
    //   init_vel_msg.data.clear();
      
    //   init_vel_msg.data.push_back(traj_[1].evaluateDeBoorT(t_cur).norm());
    //   init_vel_msg.data.push_back(traj_[1].evaluateDeBoorT(t_cur+0.4).norm());
    //   init_vel_msg.data.push_back(traj_[1].evaluateDeBoorT(t_cur+0.8).norm());
    //   init_vel_msg.data.push_back(traj_[1].evaluateDeBoorT(t_cur+1.0).norm());
    //   replan_init_vel_pub_.publish(init_vel_msg);
    //   ROS_WARN_STREAM_THROTTLE(0.1, "t_cur: " << t_cur << ", traj_duration_: " << traj_duration_);
    // }
    // else
    // {
    //   std_msgs::Float64 msg;
    //   msg.data = 0.0;
    //   get_new_traj_pub_.publish(msg);
    // }

    // 如果是直接从bsplie里面读取速度和角速度的话，就打开下面这一段。否则就是通过mpc算的。
    if(0){
      Eigen::Vector3d pos, vel, acc, pos_f;
      double yaw, yawdot;
    
      if (t_cur < traj_duration_ && t_cur >= 0.0) {
        pos = traj_[0].evaluateDeBoorT(t_cur);
        vel = traj_[1].evaluateDeBoorT(t_cur);
        acc = traj_[2].evaluateDeBoorT(t_cur);
        yaw = traj_[3].evaluateDeBoorT(t_cur)[0];
        yawdot = traj_[4].evaluateDeBoorT(t_cur)[0];
    
        double tf = min(traj_duration_, t_cur + 2.0);
        pos_f = traj_[0].evaluateDeBoorT(tf);
    
      } else if (t_cur >= traj_duration_) {
        /* hover when finish traj_ */
        pos = traj_[0].evaluateDeBoorT(traj_duration_);
        vel.setZero();
        acc.setZero();
        yaw = traj_[3].evaluateDeBoorT(traj_duration_)[0];
        yawdot = traj_[4].evaluateDeBoorT(traj_duration_)[0];
    
        pos_f = pos;
    
      } else {
        cout << "[Traj server]: invalid time." << endl;
      }

      double yaw_error = yaw - state_(2);
      
      yaw_error = Mod2Pi(yaw_error);
      if(yaw_error > M_PI) yaw_error -= 2*M_PI;
      else if (yaw_error < -M_PI) yaw_error += 2-M_PI;      
      // ROS_INFO_STREAM("desired and current: " << yaw << ", " << state_(2) << ", error: " << yaw_error);

      // const double kp = 0.02;
      // const double kd = 0.00000;
      double yaw_vel = kp_ * yaw_error + kd_ * (yaw_error - yaw_error_last_) / dt_sim_;

      double vel_val = vel.norm();
      double omega_limit = 1.0 * std::fabs(vel_val) / wheel_base_;
      // 限幅处理
      vel_val = std::clamp(vel_val, -vel_max_, vel_max_);
      yawdot = std::clamp(yawdot, -omega_limit, omega_limit);
      yaw_vel = std::clamp(yaw_vel, -omega_limit, omega_limit);

      // vel *= k_vel_ ; 
      // omega *= k_omega_;
      // 创建 cmd_vel 消息
      geometry_msgs::Twist cmd_vel;
      cmd_vel.linear.x = vel_val;          // 线速度
      cmd_vel.angular.z = yawdot * 0.75;     // 角速度
      // 发布 cmd_vel 消息
      cmd_ros_pub_.publish(cmd_vel);
      return;
    }

    VectorU u;
    const int ret = mpcPtr_->solveLegacy(state_, t_cur, dt_sim_, u);

    car_msgs::CarCmd msg;
    msg.header.frame_id = "world";
    msg.header.stamp = ros::Time::now();

    msg.a = u(0);
    msg.delta = std::min(u(1), delta_max_ / 57.3);
    cmd_pub_.publish(msg);
    if (ret == OSQP_SOLVED)
      mpcPtr_->visualization(t_cur);
    else
      ROS_ERROR_STREAM_THROTTLE(1., "MPC solve failed, braking, ret: " << ret);
    double scale_factor = ((msg.a) > -1e-3) ? 1.2 : 1.7;
    if(state_(3) < 0.0 && fabs(state_(3)) < 0.4 * vel_max_) msg.a = fabs(msg.a);

    // ------- cmd_vel 统一发布部分 --------
    double vel = state_(3) + scale_factor * dt_sim_ * msg.a;
    double omega = 1.0 * vel * std::tan(msg.delta) / wheel_base_;
    double omega_limit = 1.0 * std::fabs(vel) / wheel_base_;

    // 限幅处理
    vel = std::clamp(vel, -vel_max_, vel_max_);
    omega = std::clamp(omega, -omega_limit, omega_limit);

    // 生成并发布 cmd_vel
    geometry_msgs::Twist cmd_vel;
    cmd_vel.linear.x = vel;
    cmd_vel.angular.z = omega;
    cmd_ros_pub_.publish(cmd_vel);

    if(Diff_Model)
    {
      // 如果不是use_teb，那么就需要通过龙格库塔来更新（暂时的假）状态
      state_(3) = vel;
      step(state_, Eigen::Vector2d(vel, omega), dt_sim_);
    }
    // {
    //   std_msgs::Float64MultiArray state_vel_msg;
    //   state_vel_msg.data.push_back(state_(3));
    //   state_vel_pub_.publish(state_vel_msg);
    // }
  }

  // 订阅odom，更新当前状态，并记录历史轨迹
  void odomCallbck(const nav_msgs::Odometry::ConstPtr& msg) {
    // /clock and /car_odom have independent transports. Receiving a
    // newer sample early must neither hide a fresh measurement nor
    // allow a future velocity to drive the current brake command.
    if (research_ && msg->header.stamp > ros::Time::now()) {
      auto pos = std::lower_bound(future_odom_.begin(), future_odom_.end(), msg->header.stamp,
          [](const auto& m, ros::Time t) {return m->header.stamp < t;});
      if (pos == future_odom_.end() || (*pos)->header.stamp != msg->header.stamp)
        future_odom_.insert(pos, msg);
      if (future_odom_.size() > 10) future_odom_.pop_back();
      return;
    }
    applyOdometry(msg);
  }

  void applyOdometry(const nav_msgs::Odometry::ConstPtr& msg) {
    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;
    Eigen::Quaterniond q(msg->pose.pose.orientation.w,
                         msg->pose.pose.orientation.x,
                         msg->pose.pose.orientation.y,
                         msg->pose.pose.orientation.z);
    if (research_) {
      const auto& stamp = msg->header.stamp;
      if (stamp.isZero() || !std::isfinite(x) || !std::isfinite(y) || !q.coeffs().allFinite() ||
          std::abs(q.norm() - 1.0) > 1e-3 || !std::isfinite(msg->twist.twist.linear.x) ||
          !std::isfinite(msg->twist.twist.linear.y)) return;
      if (init_odom_ && stamp <= odom_stamp_) {
        if (ros::Time::now() >= odom_stamp_) return;
        handover_.reset();
        last_stop_sample_ = ros::Time();
        stopped_count_ = 0;
      }
      odom_stamp_ = stamp;
    }
    Eigen::Vector3d rot_x = q.toRotationMatrix().block(0, 0, 3, 1);
    double yaw_angle         = atan2(rot_x(1), rot_x(0));
    Eigen::Vector2d v(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
    double vel_angle = atan2(msg->twist.twist.linear.y, msg->twist.twist.linear.x);
    double angle_diff = vel_angle - yaw_angle;
    angle_diff = Mod2Pi(angle_diff);
    if(abs(angle_diff) > 0.75 * M_PI)
    {
      // ROS_WARN("The car is running backward!");
      state_ << x, y, yaw_angle, -v.norm();
    }
    else
      state_ << x, y, yaw_angle, v.norm();
    init_odom_ = true;
    // std::cout << "odomCallbck :" << state_.transpose() << std::endl;
    // traj_real_.push_back(
    //     Eigen::Vector3d(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z));

    // if (traj_real_.size() > 10000) traj_real_.erase(traj_real_.begin(), traj_real_.begin() + 1000);
    // std::cout << "odomCallback end error?" << std::endl;
  }


  void bsplineCallback(const plan_manage::BsplineConstPtr &msg)
  {
    if (research_) {
      handover_.accept(*msg, ros::Time::now());
      return;
    }
    // parse pos traj
    Eigen::MatrixXd pos_pts(msg->pos_pts.size(), 3);
    Eigen::VectorXd knots(msg->knots.size());
    for (size_t i = 0; i < msg->knots.size(); ++i) {
      knots(i) = msg->knots[i];
    }
    for (size_t i = 0; i < msg->pos_pts.size(); ++i) {
      pos_pts(i, 0) = msg->pos_pts[i].x;
      pos_pts(i, 1) = msg->pos_pts[i].y;
      pos_pts(i, 2) = msg->pos_pts[i].z;
    }

    //这里的0.1是节点的internal，是随便给的，setKnot会将这里设置的0.1替换
    NonUniformBspline pos_traj(pos_pts, msg->order, 0.1);
    pos_traj.setKnot(knots);

    // parse yaw traj
    Eigen::MatrixXd yaw_pts(msg->yaw_pts.size(), 1);
    for (size_t i = 0; i < msg->yaw_pts.size(); ++i) {
      yaw_pts(i, 0) = msg->yaw_pts[i];
    }
    NonUniformBspline yaw_traj(yaw_pts, msg->order, msg->yaw_dt);

    start_time_ = msg->start_time;
    traj_id_ = msg->traj_id;

    traj_.clear();
    traj_.push_back(pos_traj);
    traj_.push_back(traj_[0].getDerivative());
    traj_.push_back(traj_[1].getDerivative());
    traj_.push_back(yaw_traj);
    traj_.push_back(yaw_traj.getDerivative());

    traj_duration_ = traj_[0].getTimeSum();
    // mpcPtr_->setBsplineTraj(traj_);   //在mpc的循环里面才设置轨迹
    // double traj_duration_yaw = yaw_traj.getTimeSum();
    //虽然控制点的节点向量不同，但是duration是相同的
    // std::cout << "position duration: " << traj_duration_ << ", yaw duration: " << traj_duration_yaw << std::endl;
    receive_traj_ = true;
    init_path_set_ = false;

    arrive_goal = false;//每次有新的路径进来，说明就没有到达终点
    mpc_pause = false;
    get_new_traj = 1;
    // ROS_WARN("Receive New Traj!!");
    return;
  }

  //收到replan信号之后，通过更改traj_duration_结束对当前轨迹的跟踪
  void replanCallback(std_msgs::Empty msg) 
  {
    /* reset duration */
    const double time_out = 0.1;
    ros::Time time_now = ros::Time::now();
    double t_stop = (time_now - start_time_).toSec() + time_out;
    traj_duration_ = min(t_stop, traj_duration_);
    mpcPtr_->setTrajDuration(traj_duration_);
  }
  //清空内存
  void newCallback(std_msgs::Empty msg) 
  {
    traj_cmd_.clear();
    traj_real_.clear();
  }

  void pauseCallback(std_msgs::Empty msg) 
  {
    if (research_) {
      handover_.reset();
      issued_.clear();
      future_odom_.clear();
      // A deliberate pause can precede a clock rewind. Measurements
      // delivered after the pause already belong to the new timeline.
      last_tick_ = ros::Time();
      init_odom_ = false;
      last_stop_sample_ = ros::Time();
      stopped_count_ = 0;
      return;
    }
    mpc_pause = true;
    ROS_WARN("Now mpc pause, waiting ...");
  }

 public:
  void onInit(void) {
    ros::NodeHandle nh(getPrivateNodeHandle());
    std::cout << "now init Car Mpc" << std::endl;
    nh.param("research/enabled", research_, false);
    if (research_) {
      if (!nh.param("/use_sim_time", false) || nh.param("research/read_only", true) ||
          !nh.param("research/sim_pose", false) || nh.param("research/diff_model", true) ||
          nh.param("car_mpc/Diff_Model", true) || !loadResearchLimits(nh)) {
        NODELET_FATAL("Research control requires a simulated bicycle and a live planning session");
        return;
      }
      invalidate_sub_ = nh.subscribe<std_msgs::Int64>("/tgh_research/invalidate_through", 10,
          [this](const std_msgs::Int64::ConstPtr& msg) { handover_.invalidate(msg->data); });
      status_pub_ = nh.advertise<std_msgs::String>("/tgh_research/control", 1, true);
      active_pub_ = nh.advertise<std_msgs::Int64>("/tgh_research/active", 10);
    }
    mpcPtr_ = std::make_shared<CarMpc>(nh);
    nh.getParam("car_mpc/dt", dt_);
    nh.getParam("car_mpc/delta_max", delta_max_);
    if (research_) delta_max_ *= M_PI / 180.0;
    nh.getParam("car_mpc/wheel_base", wheel_base_);
    nh.getParam("car_mpc/v_max", vel_max_);
    nh.getParam("car_mpc/k_vel", k_vel_);
    nh.getParam("car_mpc/k_omega", k_omega_);
    nh.getParam("car_mpc/k_p", kp_);
    nh.getParam("car_mpc/k_d", kd_);
    nh.getParam("car_mpc/Diff_Model", Diff_Model);
    std::cout << "vel_max_: " << vel_max_ << ", kp_: " << kp_ << ", kd_: " << kd_ <<  std::endl;
    vel_odom_ = 0.0;
    // Debug    
#ifdef DEBUG_MODE
    if (!research_) dt_ = 0.04;
#endif

    mpcplan_timer_ = nh.createTimer(ros::Duration(dt_sim_), &Nodelet::mpcplan_timer_callback, this);

    odom_sub_ = nh.subscribe<nav_msgs::Odometry>("odometry", 10, &Nodelet::odomCallbck, this);
    cmd_pub_ = nh.advertise<car_msgs::CarCmd>("cmd", 100);
    cmd_ros_pub_ = nh.advertise<geometry_msgs::Twist>("cmd_ros", 100);
    get_new_traj_pub_ = nh.advertise<std_msgs::Float64>("/car_simulator/get_new_traj", 10);
    state_vel_pub_ = nh.advertise<std_msgs::Float64MultiArray>("/car_simulator/state_vel_mpc", 10);
    // replan_sub_的信号会先发布，收到之后就把traj_duration_设当前时间+0.01s，让对当前轨迹的跟踪停下来
    // 然后才会重新收到新的bspline，用重置一遍开始跟踪新的traj
    bspline_sub_ = nh.subscribe<plan_manage::Bspline>("/planning/bspline",10, 
                   &Nodelet::bsplineCallback, this, ros::TransportHints().tcpNoDelay());
    if (!research_) replan_sub_ = nh.subscribe<std_msgs::Empty>("/planning/replan",10,
                   &Nodelet::replanCallback, this, ros::TransportHints().tcpNoDelay());
    // new_sub_     = nh.subscribe<std_msgs::Empty>("/planning/new",10, 
    //                &Nodelet::newCallback, this, ros::TransportHints().tcpNoDelay());   
    mpc_pause_sub_ = nh.subscribe<std_msgs::Empty>("/car_simulator/mpc_pause",10, 
                   &Nodelet::pauseCallback, this, ros::TransportHints().tcpNoDelay()); 
    std::cout << "car mpc init success!-----" << std::endl;        
  }
};
}  // namespace car_mpc

#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(car_mpc::Nodelet, nodelet::Nodelet);
