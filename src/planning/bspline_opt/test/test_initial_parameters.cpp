#include <gtest/gtest.h>
#include <bspline_opt/bspline_optimizer.h>

TEST(InitialSpline, mode_guard) {
  ros::NodeHandle nh("~");
  nh.setParam("research/enabled", true);
  nh.setParam("search_2D/wheel_base", 0.7);
  nh.setParam("search_2D/steering_angle", 35.5);
  fast_planner::BsplineOptimizer optimizer;
  optimizer.setParam(nh);
  EXPECT_NEAR(0.9813638061334352, optimizer.min_r_, 1e-10);
}

TEST(InitialSpline, turn_cost_uses_current_interval_and_both_adjacent_turns) {
  using Point = Eigen::Vector3d;
  fast_planner::BsplineOptimizer opt;
  opt.min_r_ = 1.;
  opt.stop_signal_ = true;
  std::vector<Point> q{{0,0,0},{.5,0,0},{.5,.5,0},{1,.5,0}};
  std::vector<Point> grad(q.size());
  auto evaluate = [&](double dt) {
    opt.bspline_interval_ = dt;
    double cost;
    opt.calcCtrlPtYawCost(q, cost, grad);
    return cost;
  };
  double first = evaluate(.1);
  EXPECT_GT(first, 0.);
  EXPECT_NEAR(first/4, evaluate(.2), 1e-8);
  const double tangent = grad[1].y();
  q[1].y() += 1e-6;
  double plus = evaluate(.2);
  q[1].y() -= 2e-6;
  EXPECT_NEAR(tangent, (plus - evaluate(.2))/2e-6, 1e-5);
  q = {{0,0,0},{.5,0,0},{0,0,0},{0,0,0}};
  EXPECT_TRUE(std::isfinite(evaluate(.2)));
  for (const auto& g : grad) EXPECT_TRUE(g.allFinite());
}

TEST(InitialSpline, perception_handles_straight_and_stationary_segments) {
  fast_planner::BsplineOptimizer opt;
  opt.order_ = 3;
  opt.bspline_interval_ = .1;
  opt.tfov_ = 0.;
  opt.pfov_ = {.1,0,0};
  opt.v_fov_ = {-1.,0,0};
  std::vector<Eigen::Vector3d> q{{0,0,0},{.1,0,0},{.2,0,0},{.3,0,0},{.3,0,0},{.3,0,0}};
  std::vector<Eigen::Vector3d> grad(q.size());
  double cost;
  opt.calcPerceptionCost(q, cost, grad);
  EXPECT_TRUE(std::isfinite(cost));
  EXPECT_TRUE(opt.perception_step_valid_);
  for (const auto& g : grad) EXPECT_TRUE(g.allFinite());
  for (auto& p : q) p.x() -= .6;
  opt.calcPerceptionCost(q, cost, grad);
  EXPECT_FALSE(opt.perception_step_valid_);
  EXPECT_TRUE(std::isfinite(cost));
  EXPECT_LT(grad[1].x(), 0.);
  for (const auto& g : grad) EXPECT_TRUE(g.allFinite());
  opt.idx_c_ = 0;
  EXPECT_EQ(opt.findInitTs(), 0.);
  opt.idx_c_ = 2;
  opt.bspline_pts_ = {{0,100,0},{0,80,0}};
  opt.pf_.setZero();
  opt.v_c_ = Eigen::Vector3d::UnitX();
  opt.dlmin_ = opt.wnl_ = opt.ds_bar_ = 0.;
  EXPECT_EQ(opt.findInitTs(), opt.t_sample_);
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "test_initial_parameters");
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
