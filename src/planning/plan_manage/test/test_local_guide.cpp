#include <gtest/gtest.h>
#include <plan_manage/local_guide.h>
#include <algorithm>

namespace tgh {
namespace {
using Path = std::vector<Vec>;
const Path straight{{0,0},{8,0}};
constexpr double clearance = .41;

Scene corner(double side) {
  Scene scene{};
  auto& g = scene.grid;
  g = {140,100,.1,{-3,-5},std::vector<char>(14000,0),{}};
  for (int j=0; j<g.ny; ++j) for (int i=0; i<g.nx; ++i) {
    const Vec p = g.center(i,j);
    auto& cell = g.cells[j*g.nx+i];
    if (std::abs(p.y())>4) cell=1;
    if (side*p.y()<-.6 && p.x()>2.3 && p.x()<2.6) cell=1;
    if (side*p.y()<-.6 && p.x()>2.6 && p.x()<3.6) cell=-1;
  }
  return scene;
}

double height(const Path& path, double x) {
  for (size_t i=1; i<path.size(); ++i) {
    const Vec a=path[i-1], b=path[i];
    if (x>=a.x() && x<=b.x() && b.x()>a.x())
      return a.y()+(x-a.x())*(b.y()-a.y())/(b.x()-a.x());
  }
  return NAN;
}

TEST(LocalGuide, oncoming_uses_the_visible_side_and_keeps_it) {
  for(double s:{1.,-1.}) {
    Scene scene=corner(s);
    scene.tracks.push_back({7,0,{7.5,0},{-.5,0},.45,.05,true,true,5});
    const Path prefix{{0,0},{5.4,0}};
    auto guide=oncomingGuide(scene,prefix,{8,0},{},1.45);
    ASSERT_GT(guide.size(),2u);
    EXPECT_EQ(guide.front(),prefix.front());
    EXPECT_EQ(guide.back(),prefix.back());
    EXPECT_GT(s*guide[1].y(),2.);
    auto& g=scene.grid;
    std::fill(g.cells.begin(),g.cells.end(),0);
    scene.tracks[0].p={5,0};
    Path shifted{{2,1.5*s},{8,0}};
    guide=oncomingGuide(scene,shifted,{8,0},{},1.45);
    ASSERT_GT(guide.size(),2u);
    EXPECT_NEAR(s*guide[1].y(),2.45,.1);
    // A newly occluded return cannot justify crossing back to the
    // opposite side. Keep the turn within the visible prefix.
    for(int y=0;y<g.ny;++y)for(int x=75;x<g.nx;++x)g.cells[y*g.nx+x]=-1;
    guide=oncomingGuide(scene,shifted,{8,0},{},1.45);
    ASSERT_GT(guide.size(),2u);
    EXPECT_GT(s*guide[1].y(),2.);
    EXPECT_LT(guide[guide.size()-2].x(),4.5);
  }
}

TEST(LocalGuide, oncoming_does_not_override_a_gate_or_unrelated_motion) {
  auto scene=corner(0);
  scene.tracks.push_back({7,0,{7.5,0},{-.5,0},.45,.05,true,true,5});
  auto& t=scene.tracks.front();
  auto pass=[&] {return oncomingGuide(scene,straight,{8,0},{},1.45);};
  ASSERT_FALSE(pass().empty());
  t.trusted=false;
  EXPECT_TRUE(pass().empty());
  t.trusted=true;
  t.stamp=-.1;
  EXPECT_TRUE(pass().empty());
  t.stamp=0;
  for(Vec v:Path{{.5,0},{0,.5},{-.1,0},{-.3,.6}}) {
    t.v=v;
    EXPECT_TRUE(pass().empty());
  }
  t.v={-.5,0};
  t.p={7.5,2.5};
  EXPECT_TRUE(pass().empty());
  t.p={-1,0};
  EXPECT_TRUE(pass().empty());
  t.p={5,0};
  EXPECT_TRUE(oncomingGuide(scene,{{0,0},{2,2},{8,0}},{8,0},{},1.45).empty());
  auto& g=scene.grid;
  for(int y=0;y<g.ny;++y)for(int x=50;x<=60;++x)
    if(std::abs(g.center(x,y).y())>.7)g.cells[y*g.nx+x]=1;
  EXPECT_TRUE(pass().empty());
}

TEST(LocalGuide, oncoming_is_relative_to_the_route) {
  auto scene=corner(0);
  scene.tracks.push_back({7,0,{0,3},{0,-.45},.45,.05,true,true,5});
  const Path path{{0,-3},{0,3}};
  const auto turn=oncomingGuide(scene,path,path.back(),{},1.45);
  ASSERT_GT(turn.size(),2u);
  EXPECT_GT(std::abs(turn[1].x()),2.);
  EXPECT_GT(turn[1].y(),path.front().y());
}

TEST(LocalGuide, blind_corner_and_mirror) {
  const Path left=localGuide(corner(1),straight,clearance);
  const Path right=localGuide(corner(-1),straight,clearance);
  ASSERT_GT(left.size(),straight.size());
  ASSERT_GT(right.size(),straight.size());
  EXPECT_EQ(straight.front(),left.front());
  EXPECT_EQ(straight.back(),left.back());
  EXPECT_GT(height(left,1.),.4);
  EXPECT_GT(height(left,2.4),1.1);
  EXPECT_GT(height(left,3.1),1.);
  for (double x=.1; x<8; x+=.2)
    EXPECT_NEAR(height(left,x),-height(right,x),.11);
}

TEST(LocalGuide, narrow_gate_and_cell_noise_do_not_change_side) {
  auto scene=corner(1);
  auto& g=scene.grid;
  for (int j=0; j<g.ny; ++j) for (int i=0; i<g.nx; ++i) {
    const Vec p=g.center(i,j);
    if (p.x()>2.3 && p.x()<3.6 && p.y()>.7+.1*(i%2)) g.cells[j*g.nx+i]=1;
  }
  EXPECT_EQ(straight,localGuide(scene,straight,clearance));
  std::fill(g.cells.begin(),g.cells.end(),0);
  g.cells[43*g.nx+54]=1;
  EXPECT_EQ(straight,localGuide(scene,straight,clearance));
}

TEST(LocalGuide, preserve_existing_branch_and_visible_sweep) {
  auto scene=corner(1);
  const Path upper{{0,0},{1.5,1.8},{4.5,1.8},{8,0}};
  auto& g=scene.grid;
  for (int j=0; j<g.ny; ++j) for (int i=0; i<g.nx; ++i) {
    const Vec p=g.center(i,j);
    if (p.x()>2.3 && p.x()<3.6 && p.y()<.9) g.cells[j*g.nx+i]=1;
  }
  const auto guide=localGuide(scene,upper,clearance);
  auto next=guide.begin();
  for (const Vec& point:upper) {
    next=std::find(next,guide.end(),point);
    ASSERT_NE(next,guide.end());
    ++next;
  }
  EXPECT_GE(height(guide,2.5),1.8);
  // A separate divider blocks the lateral move before the corner.
  scene=corner(1);
  for (int j=56; j<90; ++j) g.cells[j*g.nx+46]=1;
  const auto limited=localGuide(scene,straight,clearance);
  EXPECT_LE(height(limited,1.65),.6-clearance);
}

TEST(LocalGuide, occluded_lead_vehicle_is_not_a_new_passage) {
  auto scene=corner(1);
  scene.tracks.push_back({7,0,{2.4,0},{.2,0},.35,.05,true,true,4});
  EXPECT_EQ(straight,localGuide(scene,straight,clearance));
  scene.tracks.clear();
  for (int j=0; j<scene.grid.ny; ++j)
    for (int i=53; i<scene.grid.nx; ++i) scene.grid.cells[j*scene.grid.nx+i]=-1;
  EXPECT_EQ(straight,localGuide(scene,straight,clearance));
}

TEST(LocalGuide, taper_before_opposite_obstacle_and_unobserved_tail) {
  auto scene=corner(1);
  auto& g=scene.grid;
  const Vec obstacle(4,1.5);
  scene.tracks.push_back({1,0,obstacle,{0,0},.45,.04,false,false,12});
  for (int j=0; j<g.ny; ++j) for (int i=0; i<g.nx; ++i) {
    const Vec p=g.center(i,j);
    auto& cell=g.cells[j*g.nx+i];
    if (p.x()>2.6) cell=p.y()<-.6*(p.x()-.2)/2.15 ? -1 : 0;
    if ((p-obstacle).norm()<.35) cell=1;
    if (p.x()>5.5) cell=-1;
  }
  const auto guide=localGuide(scene,straight,clearance);
  EXPECT_GT(height(guide,2.4),1.05);
  EXPECT_NEAR(height(guide,5.5),0.,1e-9);
  for (double x=2; x<5.5; x+=.05)
    EXPECT_GE((Vec(x,height(guide,x))-obstacle).norm(),.35+clearance);
}

TEST(LocalGuide, rejoin_after_passing_the_blind_corner) {
  // Recorded blind10 positions, with an observed wall behind and a stopped
  // target to the left of the visible route. Neither calls for a sharp right.
  const Vec target(4,1.5);
  for (const Vec& start : Path{{2.36,.57},{2.86,.67},{3.13,.69},{3.46,.68},{3.83,.61}}) {
    auto scene=corner(1);
    auto& g=scene.grid;
    for (int j=0; j<g.ny; ++j) for (int i=0; i<g.nx; ++i) {
      const Vec p=g.center(i,j);
      auto& cell=g.cells[j*g.nx+i];
      if (cell<0) cell=0;
      if ((p-target).norm()<.35) cell=1;
    }
    const Path branch{start,{8,0}};
    SCOPED_TRACE(start.x());
    EXPECT_EQ(branch,localGuide(scene,branch,clearance));
    // Even if the parked target casts a shadow, its measured extent must
    // not be treated as an invitation to turn into the side of the room.
    scene.tracks.push_back({1,0,{3.87,1.45},{0,0},.45,.04,false,false,12});
    for (int j=0; j<g.ny; ++j) for (int i=0; i<g.nx; ++i) {
      const Vec p=g.center(i,j);
      if (p.x()>4.3 && p.y()>1.15+.3*(p.x()-4.3) && p.y()<3.9)
        g.cells[j*g.nx+i]=-1;
    }
    EXPECT_EQ(branch,localGuide(scene,branch,clearance));
  }
}

// Project the observed face and its angular shadow from the recorded
// scanner pose. Moving tracked returns are excluded from the static grid.
Scene scan(Vec start,double yaw,bool fork,Vec target,bool moving) {
  Scene scene=corner(1);
  const Vec sensor=start+.2*Vec(std::cos(yaw),std::sin(yaw));
  const Vec edge=fork?Vec(3.25,1.64):Vec(2.35,-.6);
  auto& g=scene.grid;
  const double slope=(edge.y()-sensor.y())/(edge.x()-sensor.x());
  for (int j=0; j<g.ny; ++j) for (int i=0; i<g.nx; ++i) {
    const Vec p=g.center(i,j);
    auto& cell=g.cells[j*g.nx+i];
    cell=std::abs(p.y())>=4?1:0;
    if (p.x()>edge.x()+.05 && p.y()<edge.y()+slope*(p.x()-edge.x()) &&
        (!fork || p.y()>.72)) cell=-1;
    if (std::abs(p.x()-edge.x())<.05 && p.y()<edge.y() &&
        (!fork || p.y()>.72)) cell=1;
    if (fork && p.x()>3.25 && p.x()<4.75 && p.y()<-.72) cell=1;
    if (!moving && (p-target).norm()<.35) cell=1;
  }
  const Vec v=fork?Vec(-.48,0):Vec(0,.5);
  scene.tracks.push_back({1,0,target,moving?v:Vec(0,0),.45,.04,moving,moving,12});
  return scene;
}

TEST(LocalGuide, keep_approach_while_a_distant_target_crosses) {
  // blind11, with the last target stopped past the corner.
  auto check=[](Vec start,double yaw,Vec target,bool moving) {
    SCOPED_TRACE(start.x());
    const Path branch{start,{8,0}};
    const auto guide=localGuide(scan(start,yaw,false,target,moving),branch,clearance);
    EXPECT_GT(height(guide,2.7),.8);
    EXPECT_EQ(guide.back(),branch.back());
  };
  check({.44,.02},.14,{3.87,-.87},true);
  check({1.26,.15},.06,{3.79,-.27},true);
  check({1.59,.16},.02,{3.81,.66},true);
  check({1.85,.163},.019,{3.88,1.44},false);

  // A lead travelling along the lane (or a track without a trusted
  // velocity) at the same point must not be treated as crossing it.
  auto scene=scan({1.26,.15},.06,false,{3.79,-.27},true);
  const Path branch{{1.26,.15},{8,0}};
  scene.tracks.front().trusted=false;
  EXPECT_EQ(branch,localGuide(scene,branch,clearance));
  scene.tracks.front().trusted=true;
  scene.tracks.front().v={.5,0};
  EXPECT_EQ(branch,localGuide(scene,branch,clearance));
}

TEST(LocalGuide, widen_approach_to_selected_gate_despite_static_divider_track) {
  // fork11 and fork12. Track 4 covers the front face of the divider.
  auto check=[](Vec start,double yaw,Vec target,bool moving,Vec divider,double radius) {
    SCOPED_TRACE(start.x());
    auto scene=scan(start,yaw,true,target,moving);
    scene.tracks.push_back({4,0,divider,{0,0},radius,.04,false,false,12});
    const Path branch{start,{4,2.8},{8,0}};
    const auto guide=localGuide(scene,branch,clearance);
    const Vec axis=(branch[1]-start).normalized();
    const Vec normal(-axis.y(),axis.x());
    ASSERT_GT(guide.size(),branch.size());
    EXPECT_GT(normal.dot(guide[1]-start),clearance);
    EXPECT_LT(guide[1].x(),3.25);
    EXPECT_GT(height(guide,2.75),height(branch,2.75));
    ASSERT_EQ(guide[guide.size()-2],branch[1]);
    EXPECT_EQ(guide.back(),branch.back());
    // A short return is needed if the nominal gate segment grazes an
    // unknown cell. Check the sweep, including its base and the return.
    const auto& g=scene.grid;
    const size_t join=guide.size()-2;
    for (size_t k=1; k<=join; ++k) {
      const Vec a=guide[k-1], b=guide[k];
      ASSERT_GT(axis.dot(b-a),0);
      for (int s=0; s<=20; ++s) {
        const Vec p=a+(b-a)*(s/20.);
        const Vec base=start+axis.dot(p-start)*axis;
        if ((p-base).norm()<1e-8 && k==join) continue;
        for (int j=0; j<g.ny; ++j) for (int i=0; i<g.nx; ++i) {
          if (g.at(i,j)==0) continue;
          const Vec delta=g.center(i,j)-base;
          const double t=std::clamp(normal.dot(delta),0.,(p-base).norm());
          ASSERT_GE((delta-t*normal).norm(),clearance+g.resolution*std::sqrt(.5));
        }
      }
    }
  };
  check({.58,.08},.37,{4.65,.01},true,{3.16,1.17},.74);
  check({1.41,.72},.78,{3.87,.03},false,{3.16,1.17},.74);
  check({1.92,1.12},.64,{3.87,.03},false,{3.25,1.17},.74);
  check({2.188,1.32},.63,{3.87,.03},false,{3.25,1.17},.74);
  check({2.687,1.732},.672,{3.67,-.02},false,{3.24,1.17},.71);
}

TEST(LocalGuide, start_turn_before_a_shortcut_reaches_the_divider) {
  // Reconstruct the fork15 approach with a shortcut vertex just before
  // the wall. The near face is visible, its shadow is on the next leg.
  auto check=[](Vec start,double yaw) {
    SCOPED_TRACE(start.x());
    auto scene=scan(start,yaw,true,{4,0},true);
    scene.tracks.push_back({3,0,{3.25,1.17},{0,0},.74,.04,false,false,12});
    const Path branch{start,{3.05,2.08},{5,2.3},{8,0}};
    const auto guide=localGuide(scene,branch,clearance);
    ASSERT_GT(guide.size(),branch.size());
    EXPECT_GT(height(guide,2.6),2.25);
    EXPECT_TRUE(std::equal(branch.rbegin(),branch.rend()-1,guide.rbegin()));
    const Vec axis=(branch[1]-start).normalized(), normal(-axis.y(),axis.x());
    const Vec entry=guide[1]-start;
    EXPECT_GT(normal.dot(entry),clearance);
    EXPECT_LE(normal.dot(entry),std::sqrt(.5)*axis.dot(entry)+1e-8);
  };
  check({0,0},0);
  check({.72,.16},.51);
  check({1.36,.62},.69);
  check({1.73,.93},.68);
}

TEST(LocalGuide, blind_approach_uses_the_space_already_gained) {
  // Recorded blind16 and four2 poses. As the car moves into the opening
  // the next guide should not demand another full lateral shift.
  auto check=[](Vec start,double yaw) {
    SCOPED_TRACE(start.x());
    const auto scene=scan(start,yaw,false,{3.8,-.25},true);
    const Path branch{start,{8,0}};
    const auto guide=localGuide(scene,branch,clearance);
    const Vec axis=(branch[1]-start).normalized();
    const Vec normal(-axis.y(),axis.x());
    const Vec entry=guide[1]-start;
    EXPECT_LE(normal.dot(entry),.85*axis.dot(entry)+1e-8);
    for (const Vec& p:guide) EXPECT_LE(p.y(),1.45);
    EXPECT_EQ(guide.back(),branch.back());
  };
  check({0,0},0);
  check({.56,.09},.38);
  check({.86,.27},.75);
  check({1.13,.36},.67);
  check({1.4,.69},1.04);
  check({1.3,.95},1.1);
  check({1.53,.96},1.14);
}
TEST(LocalGuide, straight_rollout_uses_interior_of_swept_strip) {
  auto scene=corner(1);
  auto boundary=localGuide(scene,straight,clearance);
  auto guide=rolloutGuide(scene,straight,clearance);
  ASSERT_GT(guide.size(),2u);
  EXPECT_NEAR(height(guide,2.4),.5*height(boundary,2.4),1e-8);
  EXPECT_GT(height(guide,2.4),clearance);
  EXPECT_EQ(guide.back(),straight.back());
  Path bend{{0,0},{3.05,2.08},{8,0}};
  EXPECT_EQ(localGuide(scene,bend,clearance),rolloutGuide(scene,bend,clearance));
}

Scene besideParkedTarget(double side) {
  auto scene=corner(0);
  const Vec center(4.,1.5*side);
  scene.tracks.push_back({7,0,center,{0,0},.44,.035,false,false,12});
  auto& g=scene.grid;
  for(int j=0;j<g.ny;++j)for(int i=0;i<g.nx;++i) {
    const auto p=g.center(i,j);
    if((p-center).norm()<.35)g.cells[j*g.nx+i]=1;
    if(p.x()>4.3 && side*p.y()>1.4)g.cells[j*g.nx+i]=-1;
  }
  return scene;
}

TEST(LocalGuide, restore_clearance_before_a_stationary_side_shadow) {
  // Emerging from a corner, the direct connector would stay close to
  // the stopped crossing target until the vehicle has passed its shadow.
  for(double side:{-1.,1.}) {
    auto scene=besideParkedTarget(side);
    const Path route{{2.6,side*.46},{8.,0}};
    const auto guide=rolloutGuide(scene,route,clearance);
    EXPECT_EQ(guide.front(),route.front());
    EXPECT_EQ(guide.back(),route.back());
    const double shift=side*(height(route,4.)-height(guide,4.));
    EXPECT_GT(shift,scene.grid.resolution);
    EXPECT_LE(shift,clearance);
    // Past the occluder the forward scan sees the road again.
    for(auto& cell:scene.grid.cells)if(cell<0)cell=0;
    const Path passed{{4.3,side*.35},{8.,0}};
    EXPECT_EQ(passed,rolloutGuide(scene,passed,clearance));
    // A new scan after already gaining lateral clearance must not
    // accumulate another full shift.
    const Path clear{{3.1,-side*.25},{8.,0}};
    EXPECT_EQ(clear,rolloutGuide(scene,clear,clearance));
  }
}

TEST(LocalGuide, side_shadow_needs_current_evidence_and_a_free_return) {
  const Path route{{2.6,.46},{8.,0}};
  auto scene=besideParkedTarget(1.);
  auto& t=scene.tracks.front();
  auto unchanged=[&](const char* label){EXPECT_EQ(route,rolloutGuide(scene,route,clearance))<<label;};
  t.stamp=-.1;
  unchanged("stale");
  t.stamp=0.;
  t.moving=true;
  t.v={0,.4};
  unchanged("moving");
  t.moving=false;
  t.v=Vec::Zero();
  scene.tracks.push_back({8,0,{3.8,.36},{.3,0},.35,.04,true,true,8});
  unchanged("lead");
  scene.tracks.pop_back();
  auto& g=scene.grid;
  for(int status:{1,-1}) {
    for(int j=0;j<g.ny;++j)for(int i=0;i<g.nx;++i) {
      const auto p=g.center(i,j);
      if(p.x()>3.1 && p.x()<4.6 && p.y()<-.3)g.cells[j*g.nx+i]=status;
    }
    // A separate occlusion may already bias the guide upward. A parked
    // target cannot justify shifting into the blocked lower side.
    const auto guide=rolloutGuide(scene,route,clearance);
    for(double x=3.;x<4.6;x+=.1)
      EXPECT_GE(height(guide,x),height(route,x)-1e-8);
  }
}
}  // namespace
}  // namespace tgh

namespace tgh {
namespace {
TEST(LocalGuide, short_collinear_vertices_do_not_hide_the_turn) {
  Vec start(1.16,.65);
  auto scene=scan(start,.87,true,{4,0},true);
  scene.tracks.push_back({3,0,{3.25,1.17},{0,0},.74,.04,false,false,12});
  const Path branch{start,{3.08,2.06},{3.38,2.08},{4.36,2.08},{4.89,2.08},{8,0}};
  const auto guide=rolloutGuide(scene,branch,clearance);
  ASSERT_GT(guide.size(),branch.size());
  EXPECT_GT(height(guide,2.6),2.25);
  EXPECT_TRUE(std::equal(branch.rbegin(),branch.rend()-1,guide.rbegin()));
}
TEST(LocalGuide, reserve_room_for_a_crossing_target) {
  Vec start(.81,.15);
  auto scene=scan(start,.33,false,{4,-1},true);
  const Path branch{start,{8,0}};
  const auto guide=rolloutGuide(scene,branch,clearance);
  ASSERT_GT(guide.size(),2u);
  const Vec axis=(branch.back()-start).normalized();
  const Vec normal(-axis.y(),axis.x());
  EXPECT_GT((guide[1]-start).dot(normal),0.);
  EXPECT_LE((guide[1]-start).dot(normal),clearance+1e-8);
}
}
}

namespace tgh {
namespace {
TEST(LocalGuide, taper_before_an_uninflated_bend) {
  // The end of a visible EGVG connector is valid for the centerline,
  // but the grid's half-diagonal plus footprint reaches the corner.
  const Vec start(1.35,.95);
  auto scene=scan(start,.86,true,{4,0},false);
  scene.tracks.push_back({3,0,{3.25,1.17},{0,0},.74,.04,false,false,12});
  const Path branch{start,{3.08,2.06},{3.38,2.08},{5,2.08},{8,0}};
  auto& g=scene.grid;
  g.cells[66*g.nx+62]=1;
  const auto guide=rolloutGuide(scene,branch,clearance);
  ASSERT_GT(guide.size(),branch.size());
  EXPECT_GT(height(guide,2.45),height(branch,2.45)+.4);
  EXPECT_TRUE(std::equal(branch.rbegin(),branch.rend()-1,guide.rbegin()));
}

TEST(LocalGuide, reserve_return_after_partly_clearing_shadow) {
  const Vec start(1.53,.33);
  const Path branch{start,{8,0}};
  const Vec axis=(branch.back()-start).normalized();
  const Vec normal(-axis.y(),axis.x());
  for(bool moving:{true,false}) {
    const auto scene=scan(start,.26,false,moving?Vec(4,-.24):Vec(4,1.5),moving);
    const auto guide=rolloutGuide(scene,branch,clearance);
    for(const auto& p:guide)EXPECT_LE((p-start).dot(normal),.5*clearance);
  }
}
}
}

namespace tgh {
namespace {
TEST(LocalGuide, keep_side_clearance_along_a_measured_divider) {
  for(double side:{1.,-1.}) {
    Scene scene=corner(side);
    auto& g=scene.grid;
    for(int j=0;j<g.ny;++j)for(int i=0;i<g.nx;++i) {
      const Vec p=g.center(i,j);
      g.cells[g.nx*j+i]=std::abs(p.y())>=4 ||
        (p.x()>3.2 && p.x()<4.8 && side*p.y()>.7 && side*p.y()<1.7);
    }
    for(const auto& leg:std::vector<Path>{{{1.78,1.81},{3.13,2.08},{4.66,2.08},{8.,0}},
                                         {{2.5,2.15},{4.46,2.08},{4.79,2.07},{8.,0}}}) {
      auto path=leg;
      for(auto& point:path)point.y()*=side;
      auto guide=rolloutGuide(scene,path,clearance);
      EXPECT_GT(side*height(guide,path.front().x()+.85),2.24);
      auto next=guide.begin();
      for(const auto& point:path) {
        next=std::find(next,guide.end(),point);
        ASSERT_NE(next,guide.end());
        ++next;
      }
    }
  }
}
}
}
