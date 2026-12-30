#include <gtest/gtest.h>
#include "car_mpc.hpp"

namespace {
using namespace car_mpc;

TEST(SolverRecovery, rejected_setup_cannot_leave_a_stale_workspace) {
  osqp::IOSQP solver;
  Eigen::SparseMatrix<double> P(1, 1), A(1, 1);
  P.insert(0, 0) = A.insert(0, 0) = 1.;
  Eigen::VectorXd q(1), lower(1), upper(1);
  q << -.5;
  lower << -1.;
  upper << 1.;
  ASSERT_EQ(0, solver.setMats(P, q, A, lower, upper));
  ASSERT_EQ(0, solver.solve());
  ASSERT_EQ(OSQP_SOLVED, solver.getStatus());
  lower[0] = 2.;
  ASSERT_NE(0, solver.setMats(P, q, A, lower, upper));
  EXPECT_NE(0, solver.solve());
  EXPECT_EQ(OSQP_UNSOLVED, solver.getStatus());
  EXPECT_EQ(0, solver.getPrimalSol().size());
  lower[0] = -1.;
  q[0] = .5;
  ASSERT_EQ(0, solver.setMats(P, q, A, lower, upper));
  ASSERT_EQ(0, solver.solve());
  ASSERT_EQ(OSQP_SOLVED, solver.getStatus());
  EXPECT_NEAR(-.5, solver.getPrimalSol()[0], .002);
}

TEST(SolverRecovery, legacy_failure_brakes_from_measurement_on_first_and_later_solves) {
  CarMpc mpc{CarMpc::Settings{.5,.03,.1,30,3.,.5,1.5,45.,2.5,false,false}};
  Eigen::MatrixXd points = Eigen::MatrixXd::Zero(10,3);
  for (int i=0; i<points.rows(); ++i) points(i,0)=(i-1)*.1;
  NonUniformBspline pos(points,3,.5), yaw(Eigen::MatrixXd::Zero(10,1),3,.5);
  auto v = pos.getDerivative();
  mpc.setBsplineTraj({pos,v,v.getDerivative(),yaw,yaw.getDerivative()});
  VectorU input;
  // A speed of 1 m/s cannot reach the configured 0.5 m/s limit in one step.
  for (double speed : {1., -1.}) {
    EXPECT_NE(OSQP_SOLVED, mpc.solveLegacy({.04,0.,0.,speed},.2,.01,input));
    EXPECT_DOUBLE_EQ(-std::copysign(1.5,speed), input[0]);
    EXPECT_DOUBLE_EQ(0., input[1]);
    ASSERT_EQ(OSQP_SOLVED, mpc.solveLegacy({.04,0.,0.,.45},.2,.01,input));
    ASSERT_LT(input[0],0.);
  }
  // Reversing the last successful braking input would accelerate here.
  EXPECT_NE(OSQP_SOLVED, mpc.solveLegacy({.04,0.,0.,1.},.2,.01,input));
  EXPECT_DOUBLE_EQ(-1.5,input[0]);
  for (double speed : {-.001,0.,.001}) {
    const double a = CarMpc::brakeAcceleration(speed,1.5,.01);
    EXPECT_NEAR(0., speed + .02*a, 1e-12);
  }
}

TEST(SolverRecovery, legacy_stationary_reference_has_finite_linearization) {
  CarMpc mpc{CarMpc::Settings{.5,.03,.1,30,3.,2.,1.5,45.,2.5,false,false}};
  NonUniformBspline pos(Eigen::MatrixXd::Zero(8,3),3,.5);
  NonUniformBspline yaw(Eigen::MatrixXd::Zero(8,1),3,.5);
  auto v = pos.getDerivative();
  mpc.setBsplineTraj({pos,v,v.getDerivative(),yaw,yaw.getDerivative()});
  VectorU command;
  ASSERT_EQ(OSQP_SOLVED, mpc.solveLegacy(VectorX::Zero(), .2, .01, command));
  EXPECT_TRUE(command.allFinite());
  EXPECT_NEAR(command.norm(), 0., 1e-8);
}

// A constant-speed cubic spline is an exact solution of the bicycle model.
// The first cost term is x(t + dt), even when commands run faster than dt.
class TrackingReference : public testing::Test {
 protected:
  CarMpc mpc{CarMpc::Settings{.5, .03, .1, 50, 3., 2., 1.5, 45., 2.5}};
  void SetUp() override { cruise(); }
  void cruise() {
    Eigen::MatrixXd points=Eigen::MatrixXd::Zero(10,3);
    for(int i=0;i<points.rows();++i) points(i,0)=(i-1)*.5;
    NonUniformBspline position(points,3,.5);
    NonUniformBspline yaw(Eigen::MatrixXd::Zero(10,1),3,.5);
    auto speed=position.getDerivative();
    mpc.setBsplineTraj({position,speed,speed.getDerivative(),yaw,yaw.getDerivative()});
  }
  static NonUniformBspline clampedCubic(const Eigen::MatrixXd& points, double duration) {
    NonUniformBspline position(points,3,duration);
    Eigen::VectorXd knots(8);
    knots<<0,0,0,0,duration,duration,duration,duration;
    position.setKnot(knots);
    return position;
  }
  void loadStop(const Eigen::MatrixXd& points, double duration, double heading) {
    auto position=clampedCubic(points,duration);
    NonUniformBspline yaw(Eigen::MatrixXd::Constant(4,1,heading),3,duration);
    auto speed=position.getDerivative();
    mpc.setBsplineTraj({position,speed,speed.getDerivative(),yaw,yaw.getDerivative()});
  }
  void shortStop(double duration, double distance) {
    Eigen::MatrixXd points=Eigen::MatrixXd::Zero(4,3);
    points(2,0)=points(3,0)=distance;
    loadStop(points,duration,0.);
  }
};

TEST_F(TrackingReference, short_stop_requires_clamped_forward_edges_and_a_stationary_end) {
  Eigen::MatrixXd points=Eigen::MatrixXd::Zero(4,3);
  points(1,0)=.0054;
  points(2,0)=points(3,0)=.0134;
  const auto qualifies=[&](double duration) {
    auto cubic=clampedCubic(points,duration);
    return isShortStraightStop(cubic);
  };
  EXPECT_TRUE(qualifies(.2));
  EXPECT_FALSE(qualifies(.201));
  NonUniformBspline uniform(points,3,.2);
  EXPECT_FALSE(isShortStraightStop(uniform));
  points(1,1)=.0001;
  EXPECT_FALSE(qualifies(.2));  // curved
  points(1,1)=0.;
  points(1,0)=.015;
  EXPECT_FALSE(qualifies(.2));  // overshoot then reverse
  points(1,0)=0.;
  EXPECT_TRUE(qualifies(.2));   // rest-to-rest
  points(3,0)=.014;
  EXPECT_FALSE(qualifies(.2));  // still moving at the last knot
  points.setZero();
  EXPECT_FALSE(qualifies(.2));
}

TEST_F(TrackingReference, short_rest_to_rest_follows_the_speed_pulse) {
  constexpr double period=.01, acceleration=1.2;
  for (double duration : {.1,.2}) {
    const double distance=acceleration*duration*duration/6;
    const double reference_peak=1.5*distance/duration;
    shortStop(duration,distance);
    VectorX state=VectorX::Zero(), predicted;
    VectorU input;
    double peak=0;
    for(int i=0; i<std::lround(duration/period); ++i) {
      ASSERT_EQ(1,mpc.solveTracking(state,i*period,period,0.));
      mpc.getPredictXU(0.,predicted,input);
      ASSERT_TRUE(input.allFinite());
      EXPECT_LE(std::abs(input[0]),1.501);
      EXPECT_NEAR(input[1],0.,1e-6);
      state[0]+=period*state[3]+.5*period*period*input[0];
      state[3]+=period*input[0];
      peak=std::max(peak,state[3]);
    }
    SCOPED_TRACE(duration);
    // The 30 ms prediction grid spans three command periods. Bound
    // speed error by one command increment and lost travel by two.
    EXPECT_NEAR(peak,reference_peak,acceleration*period);
    EXPECT_NEAR(state[0],distance,2*period*reference_peak);
    EXPECT_LT(std::abs(state[3]),.02);
  }
}

TEST_F(TrackingReference, rolling_stop_tracks_speed_despite_a_millimetre_of_position_error) {
  // A two-grid stopping spline has quadratic speed controls [v0, v1, 0].
  constexpr double period=.01, duration=.2, v0=.081, v1=.12;
  const Eigen::Vector2d origin(4.2,-.25);
  for (double heading : {.003,-.7}) {
    const Eigen::Vector2d axis(std::cos(heading),std::sin(heading));
    Eigen::MatrixXd points=Eigen::MatrixXd::Zero(4,3);
    points.row(0).head<2>()=origin.transpose();
    points.row(1).head<2>()=(origin+duration*v0/3*axis).transpose();
    points.row(2).head<2>()=(origin+duration*(v0+v1)/3*axis).transpose();
    points.row(3)=points.row(2);
    loadStop(points,duration,heading);
    for (double offset : {-.001,.001}) {
      SCOPED_TRACE(::testing::Message()<<"yaw="<<heading<<" offset="<<offset);
      VectorX state, predicted;
      state << origin+offset*axis, heading, v0;
      VectorU input;
      double previous=0., max_jump=0., max_error=0.;
      for (int i=0; i<std::lround(duration/period); ++i) {
        ASSERT_EQ(OSQP_SOLVED,mpc.solveTracking(state,i*period,period,0.));
        mpc.getPredictXU(0.,predicted,input);
        ASSERT_TRUE(input.allFinite());
        EXPECT_LE(std::abs(input[0]),1.501);
        EXPECT_NEAR(input[1],0.,1e-6);
        if (i) max_jump=std::max(max_jump,std::abs(input[0]-previous));
        previous=input[0];
        state.head<2>()+=(period*state[3]+.5*period*period*input[0])*axis;
        state[3]+=period*input[0];
        const double u=(i+1)*period/duration;
        const double target=(1-u)*((1-u)*v0+2*u*v1);
        max_error=std::max(max_error,std::abs(state[3]-target));
      }
      // Stay within one 10 ms braking increment of the requested speed.
      // Even at the last knot the acceleration change should be well
      // below the full braking acceleration of 1.2 m/s².
      EXPECT_LE(max_error,1.2*period);
      EXPECT_LT(max_jump,.4);
      EXPECT_GE(state[3],0.);
    }
  }
}

TEST_F(TrackingReference, ordinary_reference_restores_its_cost_after_a_short_stop) {
  const VectorX state(.21,0.,0.,1.03);
  VectorX predicted;
  VectorU before,after;
  ASSERT_EQ(1,mpc.solveTracking(state,.2,.01,0.));
  mpc.getPredictXU(0.,predicted,before);
  shortStop(.2,.008);
  ASSERT_EQ(1,mpc.solveTracking(VectorX::Zero(),0.,.01,0.));
  cruise();
  ASSERT_EQ(1,mpc.solveTracking(state,.2,.01,0.));
  mpc.getPredictXU(0.,predicted,after);
  EXPECT_NEAR((after-before).norm(),0.,1e-8);
}

TEST_F(TrackingReference, constant_speed_does_not_accelerate) {
  ASSERT_EQ(1,mpc.solveTracking({.2,0.,0.,1.},.2,.01,0.));
  VectorX predicted;
  VectorU input;
  mpc.getPredictXU(0.,predicted,input);
  EXPECT_NEAR(0.,input[0],.01);
  EXPECT_NEAR(0.,input[1],.001);
}

TEST_F(TrackingReference, first_steering_command_respects_control_period) {
  ASSERT_EQ(1,mpc.solveTracking({.2,0.,.2,1.},.2,.01,0.));
  VectorX predicted;
  VectorU input;
  mpc.getPredictXU(0.,predicted,input);
  EXPECT_LT(input[1],0.);
  EXPECT_LE(std::abs(input[1]),2.5*.01+.001);
}

TEST_F(TrackingReference, small_heading_error_does_not_saturate_steering_rate) {
  // A half-degree mismatch at a handover should not command the same
  // steering step as the large heading error above.
  ASSERT_EQ(1,mpc.solveTracking({.2,0.,.008,1.},.2,.01,0.));
  VectorX predicted;
  VectorU input;
  mpc.getPredictXU(0.,predicted,input);
  EXPECT_LT(input[1],0.);
  EXPECT_GT(input[1],-.02);
}

TEST_F(TrackingReference, stop_when_outside_tracking_envelope) {
  EXPECT_TRUE(mpc.withinTrackingBounds({0.,.09,0.,1.},0.,.1));
  EXPECT_FALSE(mpc.withinTrackingBounds({.2,.11,0.,1.},.2,.1));
}
}  // namespace
