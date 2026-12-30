#include <gtest/gtest.h>
#include "plan_env/interval_occupancy.h"
using namespace tgh;
namespace {
Scene openRoad() {
  return {1,10,{200,200,.1,Vec(-10,-10),std::vector<char>(40000,0)},{}};
}
}
TEST(Corridor, empty_map_keeps_boundary_planes_tracks_and_current_visibility) {
  auto s=openRoad();
  Limits b;
  Cell c;
  Occupancy clear(s,b);
  ASSERT_TRUE(clear.check({Vec::Zero()},10,10,C0,&c));
  EXPECT_EQ(4u,c.planes.size());
  EXPECT_FALSE(clear.check({Vec(9.5,0)},10,10,C0,&c));
  EXPECT_EQ("unknown",clear.reason);
  EXPECT_TRUE(c.planes.empty());

  s.tracks={{42,10,{0,0},{.1,0},.15,.01,true,true,4}};
  Occupancy moving(s,b);
  EXPECT_FALSE(moving.check({Vec::Zero()},10,10,C3,&c));
  EXPECT_EQ(42,moving.blocker);
  s.grid.current_scan=true;
  Occupancy unseen(s,b);
  EXPECT_FALSE(unseen.check({Vec::Zero()},10,10,C0));
  EXPECT_EQ("unknown",unseen.reason);
}

TEST(Corridor, partial_edge_tiles_preserve_contact_and_corridor_clipping) {
  Scene s{1,10,{36,27,.1,Vec(-1,-1),std::vector<char>(36*27,0)},{}};
  auto& g=s.grid;
  Limits b;
  b.hidden_speed=b.hidden_radius=b.extra=0;
  b.ego=.1;
  g.cells[24*g.nx+32]=1;
  const Vec wall=g.center(32,24)-Vec(.05,0);
  Occupancy field(s,b);
  EXPECT_FALSE(field.check({wall-Vec(.1001,0)},10,10,C0));
  EXPECT_EQ("clearance",field.reason);
  Cell c;
  ASSERT_TRUE(field.check({wall-Vec(.35,0)},10,10,C0,&c));
  ASSERT_FALSE(c.planes.empty());
  EXPECT_NEAR(wall.x()-b.ego-1e-4,c.planes.front().b,1e-12);
  EXPECT_FALSE(field.check({wall-Vec(1,0),wall+Vec(.05,0)},10,10,C0));
  EXPECT_FALSE(field.check({wall+Vec(.2001,0)},10,10,C0));
  EXPECT_EQ("clearance",field.reason);
}

TEST(Corridor, clearance_on_a_grid_line_is_closed_on_both_axes) {
  Scene s{1,10,{24,24,.1,Vec::Zero(),std::vector<char>(24*24,0)},{}};
  s.grid.cells[3*24+3]=1;
  Limits b;
  b.hidden_speed=b.hidden_radius=b.extra=0;
  b.ego=.1;
  Occupancy field(s,b);
  // The occupied cell ends at .4. Equality at the .0002 separation
  // threshold must include the previous row, even across a tile edge.
  for(Vec p:{Vec(.5002,.35),Vec(.35,.5002)}) {
    EXPECT_FALSE(field.check({p},10,10,C0));
    EXPECT_EQ("clearance",field.reason);
  }
  EXPECT_TRUE(field.check({Vec(.35,.5003)},10,10,C0));
}

TEST(Corridor, remaining_starts_at_the_observation_even_across_clock_boundaries) {
  Limits bounds;
  bounds.timing=.01;
  for(double stamp : {1.9,2.,2.1,32.,128.}) {
    SCOPED_TRACE(stamp);
    auto scene=openRoad();
    scene.stamp=stamp;
    Occupancy field(scene,bounds);
    EXPECT_TRUE(field.remaining({Vec::Zero()},stamp,stamp+.3,C3));
    EXPECT_TRUE(field.remaining({Vec::Zero()},stamp+.005,stamp+.3,C3));
    // A new proposal still needs coverage for the entire timing margin.
    EXPECT_FALSE(field.check({Vec::Zero()},stamp,stamp+.3,C3));
    EXPECT_FALSE(field.remaining({Vec::Zero()},std::nextafter(stamp,0.),stamp+.3,C3));
    EXPECT_FALSE(field.remaining({Vec::Zero()},stamp,stamp+bounds.horizon,C3));

    // Clipping the past must retain a collision right at the scan.
    scene.tracks={{5,stamp,{.5,0},{1,0},.1,.01,true,true,3}};
    Occupancy blocked(scene,bounds);
    EXPECT_FALSE(blocked.remaining({Vec::Zero()},stamp,stamp+.3,C3));
    EXPECT_EQ("dynamic",blocked.reason);
  }
}

TEST(Corridor, invalid_times_cannot_become_valid_during_timing_expansion) {
  Limits bounds;
  bounds.timing=.01;
  auto scene=openRoad();
  Occupancy field(scene,bounds);
  EXPECT_FALSE(field.remaining({Vec::Zero()},10.1,NAN,C3));
  EXPECT_EQ("uncovered",field.reason);
  EXPECT_FALSE(field.check({Vec::Zero()},10.1,10.099,C3));
  EXPECT_EQ("uncovered",field.reason);
}

TEST(Corridor, midspan_crossing) {
  auto s=openRoad();
  s.tracks.push_back({7,10,{4,-1},{0,2},.1,.01,true,true,7});
  Limits b;b.ep=b.ev=b.accel=0;b.speed=2;
  Occupancy m(s,b);
  const Vec p(4,0);
  EXPECT_TRUE(m.check({p},10,10,C3));
  EXPECT_TRUE(m.check({p},11,11,C3));
  EXPECT_FALSE(m.check({p},10,11,C3));
  EXPECT_EQ(m.blocker,7);
  EXPECT_EQ(m.reason,"dynamic");
  EXPECT_TRUE(m.check({p},10,11,C0));
  EXPECT_FALSE(m.check({p},10,16.1,C0));
}
TEST(Corridor, earliest_crossing_in_either_track_order) {
  auto s=openRoad();
  s.tracks={{2,10,{1.37,0},{-1,0},.1,.01,true,true,7},
            {7,10,{0,.76},{0,-1},.1,.01,true,true,7},
            {1,10,{0,0},{0,0},.1,.01,false,true,7}};
  Limits b;b.ep=b.ev=b.accel=0;
  // Both approach at 1 m/s. Combined radius .51 m puts the two
  // crossings in [10.8,10.9] and [10.2,10.3], respectively.
  for(int order=0;order<2;++order) {
    Occupancy m(s,b);
    Cell cell;
    for(Model model:{C1,C2,C3}) {
      for(Cell* corridor:{static_cast<Cell*>(nullptr),&cell}) {
        EXPECT_FALSE(m.check({Vec::Zero()},10,11,model,corridor));
        EXPECT_EQ(7,m.blocker);
        EXPECT_NEAR(10.2,m.conflict_time,1e-9);
        EXPECT_EQ("dynamic",m.reason);
        EXPECT_EQ(model,m.actual);
        EXPECT_TRUE(cell.planes.empty());
      }
    }
    EXPECT_TRUE(m.check({Vec::Zero()},10,11,C0,&cell));
    EXPECT_EQ(-1,m.blocker);
    std::reverse(s.tracks.begin(),s.tracks.end());
  }
}
TEST(Corridor, simultaneous_conflicts_and_degraded_prediction) {
  auto s=openRoad();
  s.tracks={{9,10,{.76,0},{-1,0},.1,.01,true,true,7},
            {7,10,{0,.76},{0,0},.1,.01,true,false,7}};
  Limits b;b.ep=b.ev=b.accel=0;
  for(int order=0;order<2;++order) {
    Occupancy m(s,b);
    EXPECT_FALSE(m.check({Vec::Zero()},10,11,C3));
    EXPECT_EQ(7,m.blocker);
    EXPECT_NEAR(10.2,m.conflict_time,1e-9);
    EXPECT_EQ(C1,m.actual);
    EXPECT_EQ("untrusted-motion",m.fallback);
    EXPECT_EQ("untrusted-motion",m.degraded);
    EXPECT_TRUE(m.check({Vec::Zero()},10,11,C0));
    EXPECT_TRUE(m.fallback.empty());
    EXPECT_EQ("untrusted-motion",m.degraded);
    std::reverse(s.tracks.begin(),s.tracks.end());
  }
}
TEST(Corridor, expired_prediction_fails_closed_at_first_uncovered_interval) {
  auto s=openRoad();
  s.tracks={{4,4.78,{8,0},{0,0},.1,.01,true,true,7},
            {7,10,{0,.76},{0,-1},.1,.01,true,true,7}};
  Limits b;b.ep=b.ev=b.accel=0;
  Occupancy crossing(s,b);
  EXPECT_FALSE(crossing.check({Vec::Zero()},10,11,C3));
  EXPECT_EQ("dynamic",crossing.reason);
  EXPECT_EQ(7,crossing.blocker);
  EXPECT_NEAR(10.2,crossing.conflict_time,1e-9);
  s.tracks.pop_back();
  Occupancy alone(s,b);
  EXPECT_FALSE(alone.check({Vec::Zero()},10,11,C3));
  EXPECT_EQ("uncovered",alone.reason);
  EXPECT_EQ(4,alone.blocker);
  EXPECT_NEAR(10.7,alone.conflict_time,1e-9);
}
TEST(Corridor, footprint_unknown) {
  auto s=openRoad();
  Limits b;b.ego=.4;b.extra=.1;
  s.grid.cells[104*200+100]=1;
  Occupancy narrow(s,b);
  EXPECT_FALSE(narrow.check({Vec(.05,-.05)},10,10.1,C3));
  EXPECT_EQ(narrow.reason,"clearance");
  s.grid.cells[104*200+100]=-1;
  Occupancy unknown(s,b);
  EXPECT_FALSE(unknown.check({Vec(.05,-.05)},10,10.1,C3));
  EXPECT_EQ(unknown.reason,"unknown");
  EXPECT_TRUE(unknown.check({Vec(.05,-2)},10,10.1,C3));
  EXPECT_FALSE(unknown.check({Vec(.05,-2)},10,12,C3));
  b.hidden_speed=NAN;
  EXPECT_FALSE(Occupancy(s,b).check({Vec(0,0)},10,11,C3));
}

TEST(Corridor, a_new_query_does_not_report_a_previous_wall_as_the_moving_blocker) {
  auto scene=openRoad();
  scene.grid.cells[100*200+130]=1;
  scene.tracks={{7,10,{.4,.05},{0.,0.},.1,.01,true,true,3}};
  Occupancy field(scene,{});
  ASSERT_FALSE(field.check({Vec(3.05,0)},10,10.1,C0));
  ASSERT_EQ("clearance",field.reason);
  EXPECT_GT(field.conflict_cell.x(),2.);
  ASSERT_FALSE(field.check({Vec::Zero()},10,10.1,C3));
  EXPECT_EQ(7,field.blocker);
  EXPECT_EQ(scene.tracks.front().p,field.conflict_cell);
  EXPECT_TRUE(field.check({Vec::Zero()},10,10.1,C0));
  EXPECT_EQ(Vec::Zero(),field.conflict_cell);
}
TEST(Corridor, separation) {
  auto s=openRoad();
  s.grid.cells[105*200+105]=1;
  Limits b;
  Occupancy field(s,b);
  Cell c;
  const std::vector<Vec> seed={{0,0},{.1,0},{.4,0},{.6,0}};
  ASSERT_TRUE(field.check(seed,10,10.1,C3,&c));
  EXPECT_GE(c.planes.size(),4u);
  for(const auto& plane:c.planes) {
    EXPECT_NEAR(plane.n.norm(),1.,1e-9);
    for(const auto& q:seed) EXPECT_LE(plane.n.dot(q),plane.b);
  }
  bool outside=false;
  for(const auto& plane:c.planes)
    if(plane.n.dot(Vec(.55,.55))>plane.b) outside=true;
  EXPECT_TRUE(outside);
  EXPECT_FALSE(field.check({Vec(.55,.55)},10,10.1,C3));
}

TEST(Corridor, unknown_tangent) {
  auto s=openRoad();
  s.grid.resolution=1.;
  s.grid.origin.setZero();
  s.grid.cells[9*200+10]=-1;
  Limits b;b.ego=.5;b.extra=b.hidden_radius=b.hidden_speed=0;
  Occupancy field(s,b);
  EXPECT_FALSE(field.check({Vec(10.5,10.5)},10,11,C3));
}

TEST(Corridor, sealed_unknown) {
  auto s=openRoad();
  for(int y=108;y<200;y++) for(int x=0;x<200;x++)
    s.grid.cells[y*200+x]=y==108?1:-1;
  Limits b;
  // A solid observed wall has no traversable frontier. The unknown
  // region itself is still excluded, even in static-only mode.
  Occupancy blocked(s,b);
  EXPECT_TRUE(blocked.check({Vec::Zero()},10,11,C3));
  EXPECT_FALSE(blocked.check({Vec(0,1)},10,11,C0));
  s.grid.cells[108*200+100]=0;
  EXPECT_FALSE(Occupancy(s,b).check({Vec::Zero()},10,11,C3));
}

TEST(Corridor, hidden_body_cannot_exit_through_wall) {
  auto s=openRoad();
  for(int y=108;y<200;y++)for(int x=0;x<200;x++)
    s.grid.cells[y*200+x]=y==108?1:-1;
  s.grid.cells[108*200+100]=0;  // one-cell graze in an otherwise continuous wall
  Limits b;b.hidden_min_radius=.35;
  EXPECT_TRUE(Occupancy(s,b).check({Vec::Zero()},10,11,C3));
  for(int x=93;x<107;x++)s.grid.cells[108*200+x]=0;
  EXPECT_FALSE(Occupancy(s,b).check({Vec::Zero()},10,11,C3));
}

TEST(Corridor, fresh_beam_bounds_hidden_entry) {
  auto s=openRoad();
  for(int y=113;y<200;y++) for(int x=0;x<200;x++)
    s.grid.cells[y*200+x]=-1;
  Limits b;b.hidden_min_radius=.35;
  // At y=1.30 an opaque disk cannot straddle today's measured clear
  // beam at y=1.29. The whole 10 cm interface must be covered.
  for(int x=0;x<200;x++)s.grid.beam_samples.push_back({s.grid.center(x,112).x(),1.29});
  EXPECT_TRUE(Occupancy(s,b).check({Vec::Zero()},10,10.75,C3));
  EXPECT_FALSE(Occupancy(s,b).check({Vec::Zero()},10,10.91,C3));
  EXPECT_FALSE(Occupancy(s,b).check({Vec(0,1.31)},10,10,C0));
  b.hidden_min_radius=0;
  EXPECT_FALSE(Occupancy(s,b).check({Vec::Zero()},10,10.75,C3));
  b.hidden_min_radius=.35;
  s.grid.beam_samples.clear();
  EXPECT_FALSE(Occupancy(s,b).check({Vec::Zero()},10,10.75,C3));
}

TEST(Corridor, portal_uses_closest_current_beam_in_any_order) {
  auto s=openRoad();
  auto& g=s.grid;
  for(int y=113;y<200;++y)for(int x=0;x<200;++x)g.cells[y*200+x]=-1;
  Limits b;b.hidden_min_radius=.35;
  for(int x=0;x<200;++x)g.beam_samples.push_back({g.center(x,112).x(),1.201});
  EXPECT_FALSE(Occupancy(s,b).check({Vec::Zero()},10,10.81,C3));
  for(int x=0;x<200;++x)g.beam_samples.push_back({g.center(x,112).x(),1.29});
  for(int i=0;i<2;++i) {
    Occupancy field(s,b);
    EXPECT_TRUE(field.check({Vec::Zero()},10,10.81,C3));
    EXPECT_FALSE(field.check({Vec::Zero()},10,10.91,C3));
    std::reverse(g.beam_samples.begin(),g.beam_samples.end());
  }
}

TEST(Corridor, wall_hit_bounds_exposed_corner) {
  auto s=openRoad();
  // A 10 cm gap to the right of a return. The measured endpoint is
  // near the open side of its voxel, so even the far end of the
  // exposed edge lies inside an inscribed disk centred on that hit.
  for(int y=108;y<200;y++)for(int x=0;x<200;x++)
    s.grid.cells[y*200+x]=y==108?1:-1;
  for(int x=97;x<=102;x++)s.grid.cells[108*200+x]=0;
  Limits b;b.hidden_min_radius=.35;
  EXPECT_FALSE(Occupancy(s,b).check({Vec::Zero()},10,11,C3));
  s.grid.beam_samples={{-.301,.899},{.301,.899}};
  EXPECT_TRUE(Occupancy(s,b).check({Vec::Zero()},10,11,C3));
}

TEST(Corridor, hidden_disk_must_go_around_wall) {
  auto s=openRoad();
  for(int x=114;x<200;x++)for(int y:{99,100})s.grid.cells[y*200+x]=-1;
  Limits b;b.hidden_min_radius=.35;
  EXPECT_FALSE(Occupancy(s,b).check({Vec::Zero()},10,10.66,C3));
  s.grid.cells[100*200+109]=1;
  s.grid.beam_samples={{.99,.001}};
  // Crossing x=.99 requires |y-.001| >=.35. Even the nearest
  // end of the portal needs >.47 m to get there and then .23 m
  // more to reach the ego disk. A longer interval is still blocked.
  Cell cell;
  EXPECT_TRUE(Occupancy(s,b).check({Vec::Zero()},10,10.66,C3,&cell));
  EXPECT_FALSE(Occupancy(s,b).check({Vec::Zero()},10,10.95,C3));
  b.hidden_min_radius=0;
  EXPECT_FALSE(Occupancy(s,b).check({Vec::Zero()},10,10.66,C3));
}

TEST(Corridor, nearer_lateral_wall_does_not_hide_the_wall_across_the_exit) {
  auto s=openRoad();
  for(int x=114;x<200;++x)for(int y:{99,100})s.grid.cells[y*200+x]=-1;
  Limits b;b.hidden_min_radius=.35;
  // The hidden strip begins at x=1.4, |y|<=.1. The off-axis hit is
  // closer to the top of the exit but permits a straight approach.
  s.grid.cells[104*200+112]=1;
  s.grid.beam_samples={{1.21,.41}};
  EXPECT_FALSE(Occupancy(s,b).check({Vec::Zero()},10,10.69,C3));
  // To pass the second wall, the centre must reach x=.99 with at
  // least .35 lateral separation. Even from y=-.1 the tangent and arc
  // require .493 m, then at least .23 m to touch the .76 m ego envelope.
  s.grid.cells[100*200+109]=1;
  s.grid.beam_samples.push_back({.99,.001});
  for(int order=0;order<2;++order) {
    Occupancy field(s,b);
    Cell cell;
    EXPECT_TRUE(field.check({Vec::Zero()},10,10.69,C3,&cell));
    EXPECT_FALSE(cell.planes.empty());
    EXPECT_TRUE(field.remaining({Vec::Zero()},10,10.69,C3));
    // A lower bypass via (1.14,-.36) reaches (.65,-.36) in <.87 m.
    EXPECT_FALSE(field.check({Vec::Zero()},10,10.87,C3));
    EXPECT_EQ("unknown",field.reason);
    std::reverse(s.grid.beam_samples.begin(),s.grid.beam_samples.end());
  }
  b.hidden_min_radius=0.;
  EXPECT_FALSE(Occupancy(s,b).check({Vec::Zero()},10,10.69,C3));
}

TEST(Corridor, two_hits_on_the_same_wall_cannot_charge_the_same_turn_twice) {
  auto s=openRoad();
  for(int x=114;x<200;++x)for(int y:{99,100})s.grid.cells[y*200+x]=-1;
  s.grid.cells[99*200+110]=s.grid.cells[100*200+110]=1;
  s.grid.beam_samples={{1.03,.001},{1.03,-.001}};
  Limits b;b.hidden_min_radius=.35;
  Occupancy field(s,b);
  // Starting at (1.4,-.1), one tangent-arc-tangent bypass of the lower
  // hit also clears the upper hit. Reaching the ego envelope costs
  // sqrt(.37²+.099²-.35²) + .35*1.239 + sqrt(1.03²+.001²-.35²) - .76 < .80 m.
  EXPECT_TRUE(field.check({Vec::Zero()},10,10.69,C3));
  EXPECT_FALSE(field.check({Vec::Zero()},10,10.80,C3));
  EXPECT_EQ("unknown",field.reason);
  EXPECT_TRUE(field.check({Vec::Zero()},10,10.69,C3));
}

TEST(Corridor, isolated_pocket_is_not_an_exit) {
  auto s=openRoad();
  s.grid.beam_samples={{0,0}};
  for(int y=106;y<=134;y++)for(int x=75;x<=124;x++)
    if(y==106 || y==134 || x==75 || x==124)s.grid.cells[y*200+x]=1;
  s.grid.cells[120*200+100]=-1;
  Limits b;b.hidden_min_radius=.35;
  EXPECT_TRUE(Occupancy(s,b).check({Vec::Zero()},10,11.6,C3));
  EXPECT_FALSE(Occupancy(s,b).check({Vec(0,2.01)},10,10,C0));
  for(int x=92;x<=108;x++)s.grid.cells[106*200+x]=0;
  EXPECT_FALSE(Occupancy(s,b).check({Vec::Zero()},10,11.6,C3));
}

TEST(Corridor, new_shadow_replaces_historical_free_portals) {
  auto s=openRoad();
  Limits b;b.hidden_min_radius=.35;
  s.grid.current_scan=true;
  // Old scans marked the road as entirely free. This scan sees only up
  // to x=1.20. Previously visible floor beyond the cutoff is occluded.
  s.grid.beam_samples.push_back({0,0});
  for(int y=65;y<=135;++y)for(int x=65;x<112;++x)
    s.grid.beam_samples.push_back(s.grid.center(x,y));
  Occupancy o(s,b);
  EXPECT_FALSE(o.check({Vec::Zero()},10,11,C3));
  EXPECT_TRUE(o.check({Vec::Zero()},10,10.3,C3));
  EXPECT_FALSE(o.check({Vec(1.3,0)},10,10,C0));
}

TEST(Corridor, sparse_scan_keeps_both_edges_of_the_observed_columns) {
  Scene s{1,10,{31,41,1.,Vec::Zero(),std::vector<char>(31*41,0)},{}};
  auto& g=s.grid;
  g.current_scan=true;
  // The sensor visits these rows out of map order. Their neighbours
  // have historical free evidence but no samples from this scan.
  for(int y:{21,22,20})g.beam_samples.push_back(g.center(7,y));
  Limits b;
  b.ego=.01;
  b.extra=b.hidden_radius=0;
  Occupancy field(s,b);
  for(double dx:{-.25,.25}) {
    const Vec p(7.5+dx,21.5);
    EXPECT_TRUE(field.check({p},10,10.2,C3));
    EXPECT_FALSE(field.check({p},10,10.3,C3));
    EXPECT_EQ("unknown",field.reason);
    EXPECT_DOUBLE_EQ(dx<0 ? 7. : 8.,field.conflict_cell.x());
  }
  EXPECT_FALSE(field.check({g.center(7,23)},10,10,C0));
  EXPECT_EQ("unknown",field.reason);
}

TEST(Corridor, current_scan_preserves_frontiers_and_distant_obstacles) {
  Scene s{1,10,{16,11,1.,Vec::Zero(),std::vector<char>(176,0)},{}};
  auto& g=s.grid;
  g.current_scan=true;
  for(int x=0;x<g.nx;++x)g.beam_samples.push_back(g.center(x,5));
  g.cells[15]=1;
  g.cells.back()=100;
  Limits b;
  b.ego=.01;b.extra=b.hidden_radius=0;
  Occupancy field(s,b);
  // A single row has fresh evidence. Both adjacent rows can emit fronts.
  for(double dy:{-.25,.25}) {
    const Vec p(8.5,5.5+dy);
    EXPECT_TRUE(field.check({p},10,10.2,C3));
    EXPECT_FALSE(field.check({p},10,10.3,C3));
    EXPECT_EQ("unknown",field.reason);
    EXPECT_EQ(dy<0?5.:6.,field.conflict_cell.y());
  }
  // Historical free cells are unknown. Preserve even the last occupied
  // cell on the outer rows, including a nonstandard positive grid value.
  for(int y:{0,10}) {
    EXPECT_FALSE(field.check({g.center(0,y)},10,10,C0));
    EXPECT_EQ("unknown",field.reason);
    EXPECT_FALSE(field.check({g.center(15,y)},10,10,C0));
    EXPECT_EQ("clearance",field.reason);
  }
  g.current_scan=false;
  EXPECT_TRUE(Occupancy(s,b).check({g.center(0,0)},10,10,C0));
}

TEST(Corridor, partial_turn_behind_observed_wall) {
  auto s=openRoad();
  for(int x=110;x<200;x++)for(int y:{99,100})s.grid.cells[y*200+x]=-1;
  s.grid.cells[100*200+106]=1;
  s.grid.beam_samples={{.64,.001}};
  Limits b;b.hidden_min_radius=.35;
  Occupancy o(s,b);
  // After 0.27 m of travel a centre constrained to go around the
  // return has not even reached its transverse plane.
  EXPECT_TRUE(o.check({Vec::Zero()},10,10.27,C3));
  EXPECT_FALSE(o.check({Vec::Zero()},10,10.65,C3));
}
