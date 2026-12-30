#pragma once
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>

#include <algorithm>
#include <deque>
#include "iosqp.hpp"

#include "bspline/non_uniform_bspline.h"
#include "nav_msgs/Odometry.h"
#include "plan_manage/Bspline.h"
#include "std_msgs/Empty.h"
#include <std_msgs/Float64MultiArray.h>
#include "visualization_msgs/Marker.h"
#include <ros/ros.h>
#include <tf/transform_broadcaster.h>
// #include <glog/logging.h>
namespace car_mpc {

static constexpr int n = 4;  // state [x y phi v]，状态的维度
static constexpr int m = 2;  // input [a delta]，输入的维度
typedef Eigen::Matrix<double, n, n> MatrixA;//线性化时的A
typedef Eigen::Matrix<double, n, m> MatrixB;//线性化时的B
typedef Eigen::Vector4d VectorG;//线性化时的G
typedef Eigen::Vector4d VectorX;//状态向量 [x y phi v]
typedef Eigen::Vector2d VectorU;//输入向量 [a delta]
using fast_planner::NonUniformBspline;

// The local planner integrates [v0, v1, 0] over one clamped cubic.
// A rolling start has two nonzero control edges on the same forward ray.
inline bool isShortStraightStop(NonUniformBspline& position) {
  const double duration = position.getTimeSum();
  if (!(duration > 0. && duration <= .2 + 1e-9)) return false;
  const auto knots = position.getKnot();
  if (knots.size() != 8 || knots[0] != knots[3] || knots[4] != knots[7]) return false;
  const auto p = position.getControlPoint();
  if (p.rows() != 4 || p.cols() != 3 || p.row(2) != p.row(3) || p.row(0) == p.row(3))
    return false;
  if (p.row(0) == p.row(1)) return true;
  const Eigen::Vector3d a = p.row(1) - p.row(0), b = p.row(2) - p.row(1);
  // Allow roundoff from translating and rotating the straight segment.
  return a.z() == 0. && b.z() == 0. && a.dot(b) > 0. &&
         a.cross(b).squaredNorm() <= 1e-18 * a.squaredNorm() * b.squaredNorm();
}

void printf_break(int id)
{
  std::cout << "------------" << id << "-------------" << std::endl;
}

class CarMpc {
 private:
  ros::Publisher ref_pub_, traj_pub_, traj_delay_pub_, ref_pub2_;

  double ll_;//车长
  double dt_;//预测周期的时长
  double rho_;//过程的权重？
  int N_;//预测的horizon
  double rhoN_;//终端状态的权重？

  double v_max_, a_max_, delta_max_, ddelta_max_;//bound约束
  double delay_;//延迟

  bool research_ = false;
  bool path_direction_ = 1;//1表示前进
  bool if_printf_ = false;

  vector<fast_planner::NonUniformBspline> traj_;//参考轨迹
  double traj_duration_;
  double desired_v_;//期待的速度？预估的一个速度？？

  osqp::IOSQP qpSolver_;

  std::vector<VectorX> refState_;
  std::vector<VectorX> predictState_;//预测出来的state
  std::vector<VectorU> predictInput_;//预测出来的input
  std::deque<VectorU> historyInput_;//先前的input，用于有delay的场景
  int history_length_;//由于delay造成的延迟的预测周期数
  VectorX x0_observe_;//预测时的状态，由car_simulator直接龙格库塔积分得到
  std::vector<VectorX> compensateDelayX0_;
  bool useCompensate1 = 0, useCompensate2 = 0;
  // 线性化时用到的几个矩阵
  // x_{k+1} = Ad * x_{k} + Bd * u_k + gd
  MatrixA Ad_;//4*4
  MatrixB Bd_;//4*2
  VectorG gd_;//4*1

  /**整合为这样的形式，就可以直接放到求解器里面计算了？
   * osqp interface:
   * minimize     0.5 x^T P_ x + q_^T x
   * subject to   l_ <= A_ x <= u_
   **/
  // 上面公式里面的x是指要优化的量，是输入u吧？？
  // P_和q_是cost的权重矩阵
  // A_，l_，u_是整合之后的约束矩阵
  Eigen::SparseMatrix<double> P_, q_, A_, l_, u_;

  /* *
   *               /  x1  \
   *               |  x2  |
   *  lx_ <=  Cx_  |  x3  |  <= ux_
   *               | ...  |
   *               \  xN  /
   * */
  //和state相关的约束
  Eigen::SparseMatrix<double> Cx_, lx_, ux_;  // p, v constrains
  /* *
   *               /  u0  \
   *               |  u1  |
   *  lu_ <=  Cu_  |  u2  |  <= uu_
   *               | ...  |
   *               \ uN-1 /
   * */
  //和input相关的约束
  Eigen::SparseMatrix<double> Cu_, lu_, uu_;  // [a delta ] constrains
  Eigen::SparseMatrix<double> Qx_;//这个是Q_bar

  //在某点处线性化
  void linearization(const double& phi,
                     const double& v,
                     const double& delta) {
    // x_{k+1} = Ad * x_{k} + Bd * u_k + gd
    // TODO: set values to Ad_, Bd_, gd_
    // ...
    Ad_.setIdentity();  // Ad for instance
    Bd_.setZero();
    gd_.setZero();

    MatrixA Ac_;
    Ac_.setZero();
    Ac_.coeffRef(0, 2) = -1 * v * sin(phi);
    Ac_.coeffRef(0, 3) = cos(phi);
    Ac_.coeffRef(1, 2) = v * cos(phi);
    Ac_.coeffRef(1, 3) = sin(phi);
    Ac_.coeffRef(2, 3) = tan(delta)/ll_;
    Ad_ += Ac_ * dt_;

    Bd_.coeffRef(3, 0) = 1;
    Bd_.coeffRef(2, 1) = v/(ll_ * cos(delta) * cos(delta));
    Bd_ *= dt_;

    gd_(0) = v*phi*sin(phi);
    gd_(1) = -1*v*phi*cos(phi);
    gd_(2) = -1*v*delta/(ll_ * cos(delta) * cos(delta));
    gd_(3) = 0;
    gd_ *= dt_;

    return;
  }


  void calLinPoint(const double& t0, double &x, double &y, double& phi, double& v, double& delta) 
  {
    Eigen::Vector3d pos = traj_[0].evaluateDeBoorT(t0);
    Eigen::Vector3d vel = traj_[1].evaluateDeBoorT(t0);
    x = pos(0);
    y = pos(1);
    v = vel.head(2).norm();

    double yaw = traj_[3].evaluateDeBoorT(t0)[0];
    phi = yaw;
    double yawdot = traj_[4].evaluateDeBoorT(t0)[0];
    // A stopped bicycle has no steering reference from yaw rate. Dividing
    // zero yaw rate by zero speed would contaminate the linearized QP.
    delta = v > 1e-6 ? std::atan2(ll_ * yawdot, v) : 0.0;
    if(t0 >= traj_duration_)
    {
      v = 0;
      delta = 0;
    }
  }

  inline VectorX diff(const VectorX& state,
                      const VectorU& input) const {
    VectorX ds;
    double phi = state(2);
    double v = state(3);
    double a = input(0);
    double delta = input(1);
    ds(0) = v * cos(phi);
    ds(1) = v * sin(phi);
    ds(2) = v / ll_ * tan(delta);
    ds(3) = a;
    return ds;
  }

  inline void step(VectorX& state, const VectorU& input, const double dt) const {
    // Runge–Kutta
    VectorX k1 = diff(state, input);
    VectorX k2 = diff(state + k1 * dt / 2, input);
    VectorX k3 = diff(state + k2 * dt / 2, input);
    VectorX k4 = diff(state + k3 * dt, input);
    state = state + (k1 + k2 * 2 + k3 * 2 + k4) * dt / 6;
  }


 public:
  struct Settings {
    double wheel_base, dt, rho;
    int horizon;
    double rho_terminal, max_speed, max_acceleration, steering_deg, steering_rate;
    bool verbose=false, research=true;
  };

  static Settings settings(ros::NodeHandle& nh) {
    Settings s{};
    nh.getParam("car_mpc/wheel_base", s.wheel_base);
    nh.getParam("car_mpc/dt", s.dt);
    nh.getParam("car_mpc/rho", s.rho);
    nh.getParam("car_mpc/N", s.horizon);
    nh.getParam("car_mpc/rhoN", s.rho_terminal);
    nh.getParam("car_mpc/v_max", s.max_speed);
    nh.getParam("car_mpc/a_max", s.max_acceleration);
    nh.getParam("car_mpc/delta_max", s.steering_deg);
    nh.getParam("car_mpc/ddelta_max", s.steering_rate);
    nh.getParam("car_mpc/verbose", s.verbose);
    nh.param("research/enabled", s.research, false);
    return s;
  }

  explicit CarMpc(ros::NodeHandle& nh) : CarMpc(settings(nh)) {
    ref_pub_  = nh.advertise<nav_msgs::Path>("mpc_path_ref", 10);
    ref_pub2_ = nh.advertise<nav_msgs::Path>("mpc_path_ref_new", 10);
    traj_pub_ = nh.advertise<nav_msgs::Path>("mpc_path_pred", 10);
  }

  explicit CarMpc(const Settings& s)
      : ll_(s.wheel_base), dt_(s.dt), rho_(s.rho), N_(s.horizon), rhoN_(s.rho_terminal),
        v_max_(s.max_speed), a_max_(s.max_acceleration), delta_max_(s.steering_deg),
        ddelta_max_(s.steering_rate), research_(s.research), if_printf_(s.verbose) {
#ifdef DEBUG_MODE
    if (!research_) {
      ll_ = 0.4;
      dt_ = 0.04;
      rho_ = 1.0;
      N_ = 50;
      rhoN_ = 2.0;
      v_max_ = 1.5;
      a_max_ = 1.0;
      delta_max_ = 30.0;
      ddelta_max_ = 2.0;
    }
#endif

    delta_max_ = research_ ? delta_max_ * M_PI / 180.0 : delta_max_ / 57.3;
    // delta_max_ *= 1.2;
    desired_v_ = v_max_;


    // TODO: set initial value of Ad, Bd, gd
    Ad_.setIdentity();  // Ad for instance
    Bd_.setZero();
    gd_.setZero();
    // ...
    // set size of sparse matrices
    P_.resize(m * N_, m * N_);
    q_.resize(m * N_, 1);
    Qx_.resize(n * N_, n * N_);
    // stage cost
    // every        1 0 0   0  
    //          Q = 0 1 0   0
    //              0 0 rho 0
    //              0 0 0   0
    //那就是看你cost function怎么设计了，前面的两个1是x和y的位置误差，rho是对phi，对方向的跟踪？对v没有跟踪
    Qx_.setIdentity();
    for (int i = 1; i < N_; ++i) {
      Qx_.coeffRef(i * n - 2, i * n - 2) = rho_; // 这个rho_是phi的权重
      Qx_.coeffRef(i * n - 1, i * n - 1) = 0;
      // if(i <= 10)
      // {
      //   Qx_.coeffRef(i * n - 3, i * n - 3) *= 1.2; 
      //   Qx_.coeffRef(i * n - 4, i * n - 4) *= 1.2;
      // }
    }
    //这下面是设置Q_bar里面的F矩阵
    Qx_.coeffRef(N_ * n - 4, N_ * n - 4) = rhoN_;
    Qx_.coeffRef(N_ * n - 3, N_ * n - 3) = rhoN_;
    Qx_.coeffRef(N_ * n - 2, N_ * n - 2) = rhoN_ * rho_;//
    int n_cons = 4;  // [v a delta ddelta]，约束的维度。对每一个预测周期都需要约束
    A_.resize(n_cons * N_, m * N_);
    l_.resize(n_cons * N_, 1);
    u_.resize(n_cons * N_, 1);
    // [v] constrains
    Cx_.resize(1 * N_, n * N_);
    lx_.resize(1 * N_, 1);
    ux_.resize(1 * N_, 1);
    // [a delta ddelta] constrains
    Cu_.resize(3 * N_, m * N_);
    lu_.resize(3 * N_, 1);
    uu_.resize(3 * N_, 1);
    // set lower and upper boundaries
    for (int i = 0; i < N_; ++i) {
      // TODO: set stage constraints of inputs (a, delta, ddelta)
      // -a_max <= a <= a_max for instance:
      Cu_.coeffRef(i * 3 + 0, i * m + 0) = 1;
      lu_.coeffRef(i * 3 + 0, 0) = -a_max_;
      uu_.coeffRef(i * 3 + 0, 0) = a_max_;
      // ...
      Cu_.coeffRef(i * 3 + 1, i * m + 1) = 1;
      lu_.coeffRef(i * 3 + 1, 0) = -delta_max_;
      uu_.coeffRef(i * 3 + 1, 0) = delta_max_;

      // TODO: 这里可能还有问题
      if(i > 0)
      {
        Cu_.coeffRef(i * 3 + 2, (i-1) * m + 1) = -1/dt_;
        Cu_.coeffRef(i * 3 + 2, i * m + 1) = 1/dt_;
        lu_.coeffRef(i * 3 + 2, 0) = -ddelta_max_;
        uu_.coeffRef(i * 3 + 2, 0) = ddelta_max_;        
      }
      else
      {
        Cu_.coeffRef(i * 3 + 2, i * m + 1) = 1;
      }
      // if(i > 0) Cu_.coeffRef(i * 3 + 2, (i-1) * m + 1) = -1;
      // Cu_.coeffRef(i * 3 + 2, i * m + 1) = 1;
      // lu_.coeffRef(i * 3 + 2, 0) = -ddelta_max_ * dt_;
      // uu_.coeffRef(i * 3 + 2, 0) = ddelta_max_ * dt_;  


      // TODO: set stage constraints of states (v)
      // -v_max <= v <= v_max
      Cx_.coeffRef(i, i * n + 3) = 1;
      lx_.coeffRef(i, 0) = -v_max_; 
      ux_.coeffRef(i, 0) = v_max_;
    }
    // set predict mats size
    refState_    .resize(N_);    
    predictState_.resize(N_);
    predictInput_.resize(N_);
    for (int i = 0; i < N_; ++i) {
      predictInput_[i].setZero();
    }
  }

  // bool check_goal(const VectorX& x0)
  // {
  //   Eigen::Vector2d dxy = s_(s_.arcL(), 1);
  //   double phi = atan2(dxy.y(), dxy.x());
  //   if(path_direction_ == 0) phi -= M_PI;
  //   if (phi - x0(2) > M_PI) {
  //     phi -= 2 * M_PI;
  //   } else if (phi - x0(2) < -M_PI) {
  //     phi += 2 * M_PI;
  //   } 
    
  //   Eigen::Vector2d gxy = s_(s_.arcL(), 0);
  //   double dx = gxy.x() - x0.x();
  //   double dy = gxy.y() - x0.y();
  //   std::cout << "dxy: " <<  (dx * dx + dy * dy) << ", v: " << std::abs(x0(3));
  //   std::cout << ", std::abs(phi - x0(2)): " << std::abs(phi - x0(2)) << std::endl;
  //   if((dx * dx + dy * dy) < 0.1 * 0.1 && std::abs(x0(3)) < 0.03 && std::abs(phi - x0(2)) < 0.05) return true;

  //   return false;
  // }
  //TODO: 
  bool check_goal(const double &tc, const VectorX &x0)
  {
    //需要检查一下速度是不是已经降下来了
    // if(tc >)
    return false;

  }


  bool withinTrackingBounds(const VectorX& measured, double elapsed, double tolerance) {
    const auto position = traj_[0].evaluateDeBoorT(elapsed);
    return (position.head(2) - measured.head(2)).norm() <= tolerance;
  }

  int solveTracking(const VectorX& measured, double elapsed, double command_period, double steering) {
    predictInput_.front()(1) = steering;
    // The first prediction is x(t + dt). A fixed lead on top of dt makes
    // even a perfectly tracked constant-speed reference accelerate.
    return solveQP(measured, std::min(traj_duration_, elapsed + dt_), command_period);
  }

  // Leave room for the outstanding command and two ticks of deceleration.
  static double brakeAcceleration(double speed, double decel, double period, double reserve = 0.) {
    const double remaining = std::max(0., std::abs(speed) - reserve);
    return -std::copysign(std::min(decel, remaining / (2. * period)), speed);
  }

  int solveLegacy(const VectorX& measured, double elapsed, double command_period, VectorU& command) {
    int status = solveQP(measured, elapsed);
    if (status == OSQP_SOLVED) {
      if (predictInput_.front().allFinite() && predictState_.front().allFinite()) {
        command = predictInput_.front();
        return status;
      }
      status = OSQP_UNSOLVED;
    }
    command << brakeAcceleration(measured[3], a_max_, command_period), 0.;
    // The next steering-rate constraint must use the issued fallback.
    predictInput_.front() = command;
    return status;
  }

  int solveQP(const VectorX& x0_observe, const double & tc, double command_period = 0.) {
    auto x0 = x0_observe;
    x0_observe_ = x0_observe;
    //这是XX的约束，由预测出来的delta，结合ddelta_max来确定delta的上下界？
    // Only the first input follows the actual command period. Successive
    // prediction samples are still dt_ seconds apart.
    const double first_step = command_period > 0. ? command_period : dt_;
    lu_.coeffRef(2, 0) = predictInput_.front()(1) - ddelta_max_ * first_step;
    uu_.coeffRef(2, 0) = predictInput_.front()(1) + ddelta_max_ * first_step;
    bool arrive_goal = check_goal(tc, x0);
    // std::cout << "arrive the goal ?? : " << arrive_goal << std::endl;
    if(arrive_goal)
    {
      // for (int i = 0; i < N_; ++i) 
      // {
      //   predictInput_[i] = VectorU::Zero();
      //   predictState_[i] = predictMat.col(i);
      // }
      std::cout << "到达终点时的状态为：" << x0.transpose() << std::endl;
      return 2;//表示已经到达终点了
    }
    // set BB, AA, gg
    Eigen::MatrixXd BB, AA, gg;
    BB.setZero(n * N_, m * N_);
    AA.setZero(n * N_, n);
    gg.setZero(n * N_, 1);
    double t0 = tc;
    double x, y;
    double phi, v, delta;  
    double last_phi = x0(2);
    Eigen::SparseMatrix<double> qx;
    qx.resize(n * N_, 1);
    Eigen::VectorXd steering_ref(research_ ? N_ : 0);
    for (int i = 0; i < N_; ++i) {
      calLinPoint(t0, x, y, phi, v, delta);
      if (research_) steering_ref[i] = std::clamp(delta, -delta_max_, delta_max_);
      // check 当前状态和traj t0时的状态
      if(i == 0)
      {
        // std::cout << "Current state: " << x0.transpose() << ".\nTraj t0 state: " << VectorX(x, y, phi, v).transpose() << std::endl;
      }
      if (phi - last_phi > M_PI) {
        phi -= 2 * M_PI;
      } else if (phi - last_phi < -M_PI) {
        phi += 2 * M_PI;
      }
      last_phi = phi;
      linearization(phi, v, delta);//这些量都是当前状态所处轨迹上的点
      // calculate big state-space matrices
      /* *                BB                AA
       * x1    /       B    0  ... 0 \    /   A \
       * x2    |      AB    B  ... 0 |    |  A2 |
       * x3  = |    A^2B   AB  ... 0 |u + | ... |x0 + gg
       * ...   |     ...  ...  ... 0 |    | ... |
       * xN    \A^(n-1)B  ...  ... B /    \ A^N /
       *
       *     X = BB * U + AA * x0 + gg
       * */
      if (i == 0) {
        BB.block(0, 0, n, m) = Bd_;
        AA.block(0, 0, n, n) = Ad_;
        gg.block(0, 0, n, 1) = gd_;
      } else {
        // TODO: set BB AA gg
        // ...
        BB.block(n*i, m*i, n, m) = Bd_;
        for(int j = i - 1; j >= 0; --j)
        {
          BB.block(n * i, m * j, n, m) = Ad_ * BB.block(n*(i-1), m*j, n, m);
        }
        AA.block(n * i, 0, n, n) = Ad_ * AA.block(n*(i-1), 0, n, n);
        gg.block(n * i, 0, n, 1) = Ad_ * gg.block(n*(i-1), 0, n, 1) + gd_;
      }

      //这个地方不能用矩阵幂的方式来求，因为Ad_之类的在每一次迭代的时候都是变化的
      // for(int j = 0; j <= i; ++j)
      // {
      //   BB.block(n * i, m * j, n, m ) = matrixAPower(Ad_, i-j) * Bd_;
      // }
      // AA.block(n * i, 0, n, n) = matrixAPower(Ad_, i+1);
      // for(int j = 0; j <= i; ++j)
      // {
      //   gg.block(n * i, 0, n, 1) += matrixAPower(Ad_, j) * gd_;
      // }

      // TODO: set qx
      Eigen::Vector2d xy(x, y);  // reference (x_r, y_r)。这里不应该是下一个期待到达的点吗？为什么是当前的点呢？

      // cost function should be represented as follows:
      /* *
       *           /  x1  \T       /  x1  \         /  x1  \
       *           |  x2  |        |  x2  |         |  x2  |
       *  J =  0.5 |  x3  |   Qx_  |  x3  | + qx^T  |  x3  | + const.
       *           | ...  |        | ...  |         | ...  |
       *           \  xN  /        \  xN  /         \  xN  /
       * */

      // qx.coeffRef(...
      // ...
      // qx = -Qx_.toDense().block(n * i, n * i, 4, 4) transpose() * VectorX(xy(0), xy(1), phi, 0);
      qx.coeffRef(n*i + 0, 0) = -Qx_.coeffRef(n * i + 0, n * i + 0) * xy(0);
      qx.coeffRef(n*i + 1, 0) = -Qx_.coeffRef(n * i + 1, n * i + 1) * xy(1);
      qx.coeffRef(n*i + 2, 0) = -Qx_.coeffRef(n * i + 2, n * i + 2) * phi;
      qx.coeffRef(n*i + 3, 0) = -Qx_.coeffRef(n * i + 3, n * i + 3) * v;
      // qx.coeffRef(n*i + 3, 0) = -0;//本来就是让期望的末速度为0了？？
      t0 += dt_;
      t0 = t0 < traj_duration_ ? t0 : traj_duration_;
      // if(i == 0)
      //   std::cout << "desired: " << xy.transpose() << ", " << phi << ", " << v << std::endl;
      refState_[i] = VectorX(x, y, phi, v);
    }
    Eigen::SparseMatrix<double> BB_sparse = BB.sparseView();
    Eigen::SparseMatrix<double> AA_sparse = AA.sparseView();
    Eigen::SparseMatrix<double> gg_sparse = gg.sparseView();
    Eigen::SparseMatrix<double> x0_sparse = x0.sparseView();

    // state constrants propogate to input constraints using "X = BB * U + AA * x0 + gg"
    /* *
     *               /  x1  \                              /  u0  \
     *               |  x2  |                              |  u1  |
     *  lx_ <=  Cx_  |  x3  |  <= ux_    ==>    lx <=  Cx  |  u2  |  <= ux
     *               | ...  |                              | ...  |
     *               \  xN  /                              \ uN-1 /
     * */
    Eigen::SparseMatrix<double> Cx = Cx_ * BB_sparse; // N_*mN_
    Eigen::SparseMatrix<double> lx = lx_ - Cx_ * AA_sparse * x0_sparse - Cx_ * gg_sparse;//N_*1
    Eigen::SparseMatrix<double> ux = ux_ - Cx_ * AA_sparse * x0_sparse - Cx_ * gg_sparse;//N_*1

    /* *      / Cx  \       / lx  \       / ux  \
     *   A_ = \ Cu_ /, l_ = \ lu_ /, u_ = \ uu_ /
     * */
    
    //这里为什么要先转置一遍呀
    //A_的维度为4N_*mN_，所以优化变量的维度是mN_*1，还是控制量，
    //不是PPT24页里面把状态量和控制量放在一起优化，而是把对状态量的约束转换为了对控制量的约束

    Eigen::SparseMatrix<double> A_T = A_.transpose();
    A_T.middleCols(0, Cx.rows()) = Cx.transpose();
    A_T.middleCols(Cx.rows(), Cu_.rows()) = Cu_.transpose();
    A_ = A_T.transpose();
    //这里就是直接拼接起来，那么优化变量就变成了？？
    for (int i = 0; i < lx.rows(); ++i) {
      l_.coeffRef(i, 0) = lx.coeff(i, 0);
      u_.coeffRef(i, 0) = ux.coeff(i, 0);
    }
    for (int i = 0; i < lu_.rows(); ++i) {
      l_.coeffRef(i + lx.rows(), 0) = lu_.coeff(i, 0);
      u_.coeffRef(i + lx.rows(), 0) = uu_.coeff(i, 0);
    }
    Eigen::SparseMatrix<double> BBT_sparse = BB_sparse.transpose();
    P_ = BBT_sparse * Qx_ * BB_sparse;
    q_ = BBT_sparse * Qx_.transpose() * (AA_sparse * x0_sparse + gg_sparse) + BBT_sparse * qx;
    // Penalize deviations from the spline's bicycle steering, in radians
    // like the heading error. Without this term, even sub-degree handover
    // errors can alternate between the steering-rate limits on straight runs.
    if (research_) {
      for (int i = 0; i < N_; ++i) {
        const int steer = m*i + 1;
        P_.coeffRef(steer, steer) += rho_;
        q_.coeffRef(steer, 0) -= rho_ * steering_ref[i];
      }
    }
    // osqp
    Eigen::VectorXd q_d = q_.toDense();
    Eigen::VectorXd l_d = l_.toDense();
    Eigen::VectorXd u_d = u_.toDense();
    const auto setup_status = qpSolver_.setMats(P_, q_d, A_, l_d, u_d);
    if (setup_status != 0) return OSQP_UNSOLVED;
    const auto solve_status = qpSolver_.solve();
    if (solve_status != 0) return OSQP_UNSOLVED;
    int ret = qpSolver_.getStatus();
    if (ret != 1) {
      ROS_ERROR_STREAM("fail to solve QP! ret: " << ret);
      return ret;
    }
    //将很长的向量映射为矩阵
    //qpSolver_求解的只是input u，而状态x是计算出来的
    Eigen::VectorXd sol = qpSolver_.getPrimalSol();
    Eigen::MatrixXd solMat = Eigen::Map<const Eigen::MatrixXd>(sol.data(), m, N_);
    Eigen::VectorXd solState = BB * sol + AA * x0 + gg;
    Eigen::MatrixXd predictMat = Eigen::Map<const Eigen::MatrixXd>(solState.data(), n, N_);
    //然后将矩阵放到vector中去
    for (int i = 0; i < N_; ++i) {
      predictInput_[i] = solMat.col(i);
      predictState_[i] = predictMat.col(i);
    }
    return ret;
  }

  void getPredictXU(double t, VectorX& state, VectorU& input) {
    if (t <= dt_) {
      state = predictState_.front();
      input = predictInput_.front();
      return;
    }

    //输入的t一直都是0，那么下面这一段是用来干什么的呢?
    int horizon = std::floor(t / dt_);
    double dt = t - horizon * dt_;
    state = predictState_[horizon - 1];
    input = predictInput_[horizon - 1];
    double phi = state(2);
    double v = state(3);
    double a = input(0);
    double delta = input(1);
    state(0) += dt * v * cos(phi);
    state(1) += dt * v * sin(phi);
    state(2) += dt * v / ll_ * tan(delta);
    state(3) += dt * a;
  }

  // The three paths are non-latched and can be subscribed independently.
  void visualization(const double& t_start) {
    const bool spline = ref_pub_.getNumSubscribers() > 0;
    const bool reference = ref_pub2_.getNumSubscribers() > 0;
    const bool prediction = traj_pub_.getNumSubscribers() > 0;
    if (!spline && !reference && !prediction) return;

    nav_msgs::Path msg;
    msg.header.frame_id = "world";
    msg.header.stamp = ros::Time::now();
    msg.poses.resize(N_);
    for (auto& pose : msg.poses) pose.pose.position.z = -0.5;
    if (spline) {
      for (int i = 0; i < N_; ++i) {
        const double t = std::min(i * dt_ + t_start, traj_duration_);
        const auto point = traj_[0].evaluateDeBoorT(t);
        msg.poses[i].pose.position.x = point[0];
        msg.poses[i].pose.position.y = point[1];
        if (t == traj_duration_) {
          std::fill(msg.poses.begin() + i + 1, msg.poses.end(), msg.poses[i]);
          break;
        }
      }
      ref_pub_.publish(msg);
    }

    const auto publishStates = [&](const ros::Publisher& pub, const std::vector<VectorX>& states) {
      for (int i = 0; i < N_; ++i) {
        msg.poses[i].pose.position.x = states[i][0];
        msg.poses[i].pose.position.y = states[i][1];
      }
      pub.publish(msg);
    };
    if (reference) publishStates(ref_pub2_, refState_);
    if (prediction) publishStates(traj_pub_, predictState_);

    if(!if_printf_) return;
    // LOG(INFO) << "---------------" << std::endl;
    for (int i = 0; i < N_; ++i)
    {
      std::ostringstream oss;
      oss << "idx: " << i << ", (" << refState_[i].transpose() << "), "
          << ", (" << predictState_[i].transpose() << "). ";
      // LOG(INFO) << oss.str() << std::endl;
    }
    // std_msgs::Float64MultiArray msg;
    // msg.data.push_back();
    // msg.data.push_back();
    // msg.data.push_back();
    // msg.data.push_back();

    return;
  }

  void setBsplineTraj(const vector<NonUniformBspline> &traj)
  {
    traj_ = traj;
    traj_duration_ = traj_[0].getTimeSum();
    if (research_) {
      // Scale speed error by the MPC horizon to put it in metres. This
      // limits overcorrection of millimetre-scale position errors on
      // both rolling and rest-to-rest stops. Keep the terminal cost.
      const double weight = isShortStraightStop(traj_[0]) ? (dt_ * N_) * (dt_ * N_) : 0.;
      // Reset the intermediate stages on every reference change.
      for (int i = 1; i < N_; ++i) Qx_.coeffRef(i*n-1, i*n-1) = weight;
    }
    if (!research_) ROS_WARN("Set New Traj!!");
  }

  void setTrajDuration(const double & t)
  {
    traj_duration_ = t;
  }
};

}  // namespace car_mpc
