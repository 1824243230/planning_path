#include <gtest/gtest.h>
#include <plan_env/edt_environment.h>

namespace {
using Eigen::Vector3d;
using fast_planner::EDTEnvironment;
using fast_planner::PolynomialPrediction;

TEST(LegacyPredictions, missing_or_incomplete_tables_are_blocked) {
  EDTEnvironment field;
  const Vector3d p(2., 0., 0.);
  EXPECT_LE(field.minDistToAllBox(p, 2.), 0.);
  auto predictions = std::make_shared<std::vector<PolynomialPrediction>>(1);
  field.setObjPrediction(predictions);
  EXPECT_LE(field.minDistToAllBox(p, 2.), 0.);
  auto scales = std::make_shared<std::vector<Vector3d>>();
  field.setObjScale(scales);
  EXPECT_LE(field.minDistToAllBox(p, 2.), 0.);
  scales->push_back(Vector3d::Ones());
  EXPECT_LE(field.minDistToAllBox(p, 2.), 0.);
  predictions->clear();
  scales->clear();
  EXPECT_GT(field.minDistToAllBox(p, 2.), 1.);
}

TEST(LegacyPredictions, moving_box_and_invalid_measurements) {
  EDTEnvironment field;
  auto predictions = std::make_shared<std::vector<PolynomialPrediction>>(1);
  auto scales = std::make_shared<std::vector<Vector3d>>(1, Vector3d::Ones());
  auto& polys = predictions->front().polys;
  polys.assign(3, Eigen::Matrix<double, 6, 1>::Zero());
  polys[0][1] = 1.;
  field.setObjPrediction(predictions);
  field.setObjScale(scales);
  const Vector3d p(2., 0., 0.);
  EXPECT_DOUBLE_EQ(1.5, field.minDistToAllBox(p, 0.));
  EXPECT_DOUBLE_EQ(0., field.minDistToAllBox(p, 2.));
  scales->front().setZero();
  EXPECT_LE(field.minDistToAllBox(p, 0.), 0.);
  scales->front().setOnes();
  polys[0][1] = NAN;
  EXPECT_LE(field.minDistToAllBox(p, 2.), 0.);
}
}  // namespace
