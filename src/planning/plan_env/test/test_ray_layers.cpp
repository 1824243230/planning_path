#include <gtest/gtest.h>
#include "plan_env/ray_layers.h"
using namespace tgh;

TEST(Map, ground_return_only_clears_measured_in_band_prefix) {
  const Vec sensor(.55,2.05);
  const Eigen::Vector3d floor(8.55,2.05,0.), obstacle(2.55,2.05,.5);
  RayLayers m({100,50,.1,Vec::Zero(),std::vector<char>(5000,-1)},3);
  // The beam from z=.5 leaves the obstacle height band halfway to the ground.
  ASSERT_TRUE(m.scan(sensor,{floor}, {},10.,.5));
  EXPECT_TRUE(m.visibleFree({4.35,2.05}));
  EXPECT_EQ(m.grid().at(47,20),-1);
  EXPECT_EQ(m.grid().at(85,20),-1);
  EXPECT_EQ(m.grid().at(15,21),-1);
  ASSERT_TRUE(m.scan(sensor,{obstacle,floor},{},10.,.5));
  EXPECT_EQ(m.grid().at(25,20),1);
  EXPECT_FALSE(m.visibleFree({3.55,2.05}));
  ASSERT_TRUE(m.scan(sensor,{floor},{},1.,.5));
  EXPECT_FALSE(m.visibleFree({1.95,2.05}));
  EXPECT_FALSE(m.scan(sensor,{floor},{},10.,.2));
}

TEST(Map, truncated_ray_cannot_erase_wall_in_last_cell) {
  const Vec sensor(.55,2.05);
  RayLayers m({100,50,.1,Vec::Zero(),std::vector<char>(5000,-1)},3);
  ASSERT_TRUE(m.scan(sensor,{{4.59,2.05,.5}},{},10.,.5));
  // The floor ray leaves the height band at x=4.55 in the wall's cell.
  for(int i=0;i<3;++i)m.scan(sensor,{{8.55,2.05,0.}},{},10.,.5);
  EXPECT_EQ(m.grid().at(45,20),1);
  for(int i=0;i<2;++i)m.scan(sensor,{{9.55,2.05,0.}},{},10.,.5);
  EXPECT_EQ(m.grid().at(45,20),1);
  m.scan(sensor,{{9.55,2.05,0.}},{},10.,.5);
  EXPECT_EQ(m.grid().at(45,20),0);
}

TEST(Map, ray_layers) {
  RayLayers m({10,5,1.,Vec::Zero(),std::vector<char>(50,-1)},3);
  const Vec sensor(.5,2.5);
  const Eigen::Vector3d near(3.5,2.5,.5), wall(7.5,2.5,.8);
  m.scan(sensor,{near}, {},10.);
  ASSERT_EQ(m.grid().at(3,2),1);
  EXPECT_EQ(m.inflated(1.).at(3,3),1);
  Track target{1,1,near.head<2>(),Vec(1,0),.35,.05,true,true,3};
  for(int i=0;i<5;++i) m.scan(sensor,{wall,near},{target},10.);
  EXPECT_EQ(m.grid().at(2,2),0);
  EXPECT_EQ(m.grid().at(5,2),-1);
  for(int i=0;i<2;++i) m.scan(sensor,{wall},{},10.);
  EXPECT_EQ(m.grid().at(3,2),1);
  m.scan(sensor,{wall},{},10.);
  EXPECT_EQ(m.grid().at(3,2),0);
  EXPECT_NE(m.inflated(1.).at(3,3),1);
  for(int i=0;i<5;++i) m.scan(sensor,{near,wall},{target},10.);
  EXPECT_NE(m.grid().at(3,2),1);
  EXPECT_EQ(m.grid().at(7,2),1);
  EXPECT_EQ(m.grid().at(8,2),-1);
}

TEST(Map, inflation_reuses_cells_and_keeps_scan_evidence) {
  RayLayers m({8,5,1.,Vec(-2.,-1.),std::vector<char>(40,-1)},3);
  const Vec sensor(-1.5,1.5);
  ASSERT_TRUE(m.scan(sensor,{{.5,1.5,.5}},{},10.));
  const Grid first=m.grid();
  ASSERT_FALSE(first.beam_samples.empty());
  std::vector<char> cells(40,42);
  const auto* storage=cells.data();
  m.inflateCells(.75,cells);
  EXPECT_EQ(storage,cells.data());
  EXPECT_EQ(1,cells.at(2*8+3));
  EXPECT_EQ(-1,cells.at(3*8+3));
  EXPECT_EQ(first.cells,m.grid().cells);
  const Grid full=m.inflated(.75);
  EXPECT_EQ(cells,full.cells);
  EXPECT_EQ(first.beam_samples,full.beam_samples);
  EXPECT_EQ(first.current_scan,full.current_scan);
  EXPECT_EQ(first.origin,full.origin);

  // A new scan clears the first hit and sees a wall at the right edge.
  for(int i=0;i<3;++i)ASSERT_TRUE(m.scan(sensor,{{5.5,1.5,.5}},{},10.));
  m.inflateCells(.75,cells);
  EXPECT_EQ(storage,cells.data());
  EXPECT_EQ(0,cells.at(2*8+3));
  EXPECT_EQ(1,cells.at(2*8+6));
  EXPECT_EQ(m.inflated(.75).cells,cells);
  m.inflateCells(0.,cells);
  EXPECT_EQ(m.grid().cells,cells);
}

TEST(Map, grazing_ray_does_not_erase_wall) {
  RayLayers m({100,50,.1,Vec::Zero(),std::vector<char>(5000,-1)},3);
  const Vec sensor(.5,.59);
  m.scan(sensor,{{3.55,.59,.5}},{},10.);
  ASSERT_EQ(m.grid().at(35,5),1);
  for(int i=0;i<5;++i)m.scan({.5,.501},{{7.5,.501,.5}},{},10.);
  EXPECT_EQ(m.grid().at(35,5),1);
  for(int i=0;i<3;++i)m.scan(sensor,{{7.5,.59,.5}},{},10.);
  EXPECT_EQ(m.grid().at(35,5),0);
}

TEST(Map, oblique_surface) {
  RayLayers m({100,100,.1,Vec::Zero(),std::vector<char>(10000,-1)},3);
  m.scan({.1,4.5},{{3.55,4.5,.5}},{},10.);
  for(int i=0;i<4;++i)m.scan({3.55,1},{{3.55,8,.5}},{},10.);
  EXPECT_EQ(m.grid().at(35,45),1);
  for(int i=0;i<3;++i)m.scan({.1,4.5},{{8,4.5,.5}},{},10.);
  EXPECT_EQ(m.grid().at(35,45),0);
}

TEST(Map, a_new_hit_updates_the_view_used_to_clear_a_cell) {
  const Vec side(.55,4.55),front(3.55,1.);
  const Eigen::Vector3d hit(3.55,4.55,.5),far(3.55,8.55,.5);
  for(bool oblique:{false,true}) {
    SCOPED_TRACE(oblique);
    RayLayers m({100,100,.1,Vec::Zero(),std::vector<char>(10000,-1)},3);
    ASSERT_TRUE(m.scan(side,{hit},{},10.));
    ASSERT_TRUE(m.scan(front,{hit},{},10.));
    // Free rays oblique to the latest measured surface are still insufficient.
    if(oblique)for(int i=0;i<3;++i)m.scan(side,{{8.55,4.55,.5}},{},10.);
    ASSERT_EQ(1,m.grid().at(35,45));
    for(int i=0;i<2;++i)m.scan(front,{far},{},10.);
    EXPECT_EQ(1,m.grid().at(35,45));
    m.scan(front,{far},{},10.);
    EXPECT_EQ(0,m.grid().at(35,45));
    EXPECT_EQ(0,m.inflated(.3).at(35,45));
  }
}

TEST(Map, beam_evidence_is_frame_local) {
  RayLayers m({100,50,.1,Vec::Zero(),std::vector<char>(5000,-1)},3);
  ASSERT_TRUE(m.scan({1,2},{{6,2,.5}},{},10.));
  ASSERT_FALSE(m.grid().beam_samples.empty());
  EXPECT_EQ(m.grid().at(40,20),0);
  ASSERT_TRUE(m.scan({1,2},{{3,2,.5}},{},10.));
  for(const auto& p:m.grid().beam_samples) EXPECT_LE(p.x(),3.);
  EXPECT_EQ(m.grid().at(40,20),0);
}

TEST(Map, free_beam_keeps_both_sides_of_voxel) {
  RayLayers m({100,50,.1,Vec::Zero(),std::vector<char>(5000,-1)},3);
  const Vec sensor(.51,2.05);
  ASSERT_TRUE(m.scan(sensor,{{6.55,2.05,.5}},{},10.));
  const auto& samples=m.grid().beam_samples;
  ASSERT_FALSE(samples.empty());
  EXPECT_EQ(samples.front(),sensor);
  bool left=false,right=false;
  for(const Vec& p:samples) {
    if(p.x()>=3. && p.x()<3.05)left=true;
    if(p.x()>=3.05 && p.x()<3.1)right=true;
    if(p.x()>=6.5) {EXPECT_NEAR(p.x(),6.55,1e-9);}
  }
  EXPECT_TRUE(left && right);
  Track target{1,1,{3.09,2.05},Vec(1,0),.35,.05,true,true,3};
  ASSERT_TRUE(m.scan(sensor,{{3.09,2.05,.5}},{target},10.));
  EXPECT_EQ(m.grid().at(30,20),0); // Historical free, no current free witness.
  for(const Vec& p:samples)EXPECT_LT(p.x(),3.);
}
