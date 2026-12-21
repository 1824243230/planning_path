#include <gtest/gtest.h>
#include <plan_manage/route_candidates.h>

namespace {
using namespace tgh;
using Path = std::vector<Eigen::Vector3d>;
const Vec start(0, 0), goal(8, 0);
const Path direct{{0,0,0}, {8,0,0}};
const Path upper{{0,0,0}, {1,0,0}, {3,2,0}, {6,2,0}, {8,0,0}};
const Path lower{{0,0,0}, {1,0,0}, {3,-1,0}, {6,-1,0}, {8,0,0}};

Scene corridor() {
  Scene s{};
  s.grid = Grid{120, 100, .1, {-2,-5}, std::vector<char>(12000, 0)};
  for (int x = 56; x <= 65; ++x)
    for (int y = 45; y <= 60; ++y) s.grid.cells[y * 120 + x] = 1;
  return s;
}

TEST(Routes, rear_goal_needs_observed_forward_turn) {
  auto scene=corridor();
  std::fill(scene.grid.cells.begin(),scene.grid.cells.end(),0);
  const Route direct_route{7,{start,goal},8};
  Route turn=direct_route;
  guideTurn(scene,turn,M_PI,.5,.41,1);
  ASSERT_GT(turn.path.size(),3u);
  EXPECT_EQ(turn.path.front(),start);
  EXPECT_EQ(turn.path.back(),goal);
  EXPECT_EQ(turn.branch,7);
  EXPECT_EQ(turn.turn,1);
  EXPECT_LT(turn.path[1].x(),0);
  EXPECT_LT(turn.path[1].y(),0);
  EXPECT_GT(turn.length,8.);

  // Block the preferred arc, then both sides, without blocking the direct ray.
  for(int i=0;i<2;++i) {
    for(int y=0;y<100;++y)
      if(i==0 ? y<45 : y>=55)
        for(int x=0;x<35;++x)scene.grid.cells[y*120+x]=-1;
    turn=direct_route;
    guideTurn(scene,turn,M_PI,.5,.41,1);
    EXPECT_EQ(turn.turn,i==0?-1:0);
  }
  EXPECT_EQ(turn.path,direct_route.path);
}

TEST(Routes, no_turn_on_forward_or_observation_leg) {
  auto scene=corridor();
  std::fill(scene.grid.cells.begin(),scene.grid.cells.end(),0);
  Route forward{7,{start,goal},8}, prefix{2,{start,goal},9,Vec(9,0)};
  guideTurn(scene,forward,0.,.5,.41,0);
  guideTurn(scene,prefix,M_PI,.5,.41,0);
  EXPECT_EQ(forward.path.size(),2u);
  EXPECT_EQ(prefix.path.size(),2u);
}

TEST(Routes, reject_old_guide) {
  const auto scene = corridor();
  const Route old{19, {start, Vec(2,2), Vec(8,1)}, 9.0};
  EXPECT_TRUE(routes(scene, start, 0, goal, {}, &old, 3).empty());
  EXPECT_TRUE(routes(scene, start, 0, goal, {direct}, &old, 3).empty());
  EXPECT_TRUE(routes(scene, start, 0, goal, {{{0,0,0},{8,1,0}}}, &old, 3).empty());
  EXPECT_TRUE(routes(scene, start, 0, goal, {{{0,0,0},{NAN,1,0},{8,0,0}}}, nullptr, 3).empty());
  EXPECT_TRUE(routes(scene, start, 0, goal, {upper}, nullptr, 0).empty());
  EXPECT_EQ(old.path.back(), Vec(8,1));
}

TEST(Routes, yield_in_place) {
  const auto scene = corridor();
  const auto out = routes(scene, start, 0, goal, {upper, lower, direct}, nullptr, 1);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_LT(out.front().path.at(2).y(), 0);
  EXPECT_NEAR(out.front().length, 4 + 2 * std::sqrt(5.), 1e-8);
}

TEST(Routes, observation_prefix_keeps_identity_when_goal_becomes_visible) {
  auto scene = corridor();
  std::fill(scene.grid.cells.begin(), scene.grid.cells.end(), 0);
  // Reproduce the short visible approach and the slightly curved full
  // connection on the next scan of the single-channel hold scenario.
  const Vec a(3.51025,0), view(3.61025,0), b(3.51787,0);
  const Path prefix{{a.x(),0,0},{view.x(),0,0}};
  const Path through{{b.x(),0,0},{4.88350,.32439,0},{5.25738,.37979,0},{8,0,0}};
  auto first = routes(scene, a, 0, view, {prefix}, nullptr, 3, goal);
  ASSERT_EQ(1u, first.size());
  first.front().branch = 37;
  auto full = routes(scene, b, 0, goal, {through}, &first.front(), 3);
  ASSERT_EQ(1u, full.size());
  EXPECT_EQ(37, full.front().branch);
  EXPECT_EQ(goal, full.front().path.back());
  ASSERT_EQ(4u, full.front().path.size());
  EXPECT_NEAR(.32439, full.front().path[1].y(), 1e-8);
  const Vec close(4.2,0);
  const Path shortened{{b.x(),0,0},{4.2,0,0}};
  auto reduced = routes(scene, b, 0, close, {shortened}, &full.front(), 3, goal);
  ASSERT_EQ(1u, reduced.size());
  EXPECT_EQ(37, reduced.front().branch);
  EXPECT_EQ(close, reduced.front().path.back());
  auto shifted = routes(scene, b, 0, close, {shortened}, &first.front(), 3, goal);
  ASSERT_EQ(1u, shifted.size());
  EXPECT_EQ(37, shifted.front().branch);
}

TEST(Routes, wall_beyond_observation_point_preserves_only_the_visible_prefix) {
  auto scene = corridor();
  std::fill(scene.grid.cells.begin(), scene.grid.cells.end(), 0);
  const Route old{37, {start, goal}, 8.};
  const Vec view(3.5,0);
  const Path prefix{{0,0,0},{3.5,0,0}};
  scene.grid.cells[50*120+70] = 1;  // New wall at x=5 behind the observation point.
  auto reduced = routes(scene, start, 0, view, {prefix,direct}, &old, 3, goal);
  ASSERT_EQ(1u, reduced.size());
  EXPECT_EQ(37, reduced.front().branch);
  EXPECT_EQ((std::vector<Vec>{start,view}), reduced.front().path);
  EXPECT_DOUBLE_EQ(3.5, reduced.front().length);
  EXPECT_TRUE(routes(scene, start, 0, goal, {direct}, &reduced.front(), 3).empty());
  EXPECT_TRUE(routes(scene, start, 0, view, {}, &old, 3, goal).empty());

  // A distant side of the wall is not the same approach, even if this
  // shorter observation point now has a direct connection.
  const Route other{37, {start, Vec(2,2), Vec(6,2), goal}, 10.};
  auto unrelated = routes(scene, start, 0, view, {prefix}, &other, 3, goal);
  ASSERT_EQ(1u, unrelated.size());
  EXPECT_NE(37, unrelated.front().branch);
  scene.grid.cells[50*120+35] = -1;  // Lost visibility in the common section.
  auto hidden = routes(scene, start, 0, view, {prefix}, &old, 3, goal);
  ASSERT_EQ(1u, hidden.size());
  EXPECT_NE(37, hidden.front().branch);
  scene.grid.cells[50*120+35] = 1;  // A newly blocked prefix cannot be emitted.
  EXPECT_TRUE(routes(scene, start, 0, view, {prefix}, &old, 3, goal).empty());
}

TEST(Routes, observation_prefix_cannot_authorize_a_new_branch_or_goal) {
  auto scene = corridor();
  const Vec view(2.,0);
  const Path prefix{{0,0,0},{2,0,0}};
  auto first = routes(scene, start, 0, view, {prefix}, nullptr, 3, goal);
  ASSERT_EQ(1u, first.size());
  first[0].branch = 37;
  auto fork = routes(scene, start, 0, goal, {lower,upper,direct}, &first[0], 3);
  ASSERT_EQ(2u, fork.size());
  EXPECT_NE(fork[0].branch, fork[1].branch);
  for (const auto& item : fork) EXPECT_NE(37, item.branch);
  EXPECT_TRUE(routes(scene, start, 0, goal, {direct}, &first[0], 3).empty());
  auto changed = routes(scene, start, 0, view, {prefix}, &first[0], 3, Vec(7,0));
  ASSERT_EQ(1u, changed.size());
  EXPECT_NE(37, changed[0].branch);
  std::fill(scene.grid.cells.begin(), scene.grid.cells.end(), 0);
  scene.grid.cells[50*120+31] = -1;  // The old approach is no longer observed.
  auto uncertain = routes(scene, start, 0, goal, {direct}, &first[0], 3);
  ASSERT_EQ(1u, uncertain.size());
  EXPECT_NE(37, uncertain[0].branch);
}

TEST(Routes, detour) {
  auto scene = corridor();
  Path variant = upper;
  variant[2].y() += .2;
  auto a = routes(scene, start, 0, goal, {upper, lower, variant}, nullptr, 3);
  auto b = routes(scene, start, 0, goal, {variant, lower, upper}, nullptr, 3);
  ASSERT_EQ(a.size(), 2u);
  ASSERT_EQ(b.size(), a.size());
  EXPECT_NE(a[0].branch, a[1].branch);
  EXPECT_EQ(a[0].branch, b[0].branch);
  EXPECT_EQ(a[1].path, b[1].path);
  EXPECT_GT(a[1].path.at(2).y(), 1);
  a[1].branch = 37;
  auto updated = routes(scene, start, 0, goal, {variant, lower}, &a[1], 2);
  ASSERT_EQ(updated.size(), 2u);
  auto branch = std::find_if(updated.begin(), updated.end(),
                             [](const Route& r){return r.path.at(2).y() > 1;});
  ASSERT_NE(branch, updated.end());
  EXPECT_EQ(37, branch->branch);
  EXPECT_TRUE(routes(scene, start, 0, goal, {}, &a[1], 2).empty());
  std::fill(scene.grid.cells.begin(), scene.grid.cells.end(), 0);
  EXPECT_EQ(routes(scene, start, 0, goal, {lower, upper, direct}, nullptr, 3).size(), 1u);
}

TEST(Routes, local_entry_and_global_frontier) {
  auto scene = corridor();
  for (int y = 0; y < 100; ++y)
    for (int x = 90; x < 120; ++x) scene.grid.cells[y*120 + x] = -1;
  EXPECT_EQ(1u, routes(scene, start, 0, goal, {upper}, nullptr, 1).size());
  scene.grid.cells[50 * 120 + 22] = 1;
  EXPECT_TRUE(routes(scene, start, 0, goal, {upper}, nullptr, 1).empty());
}
}  // namespace

TEST(Routes, alternate_gate_requires_an_observed_divider_and_free_band) {
  auto scene = corridor();
  std::fill(scene.grid.cells.begin(), scene.grid.cells.end(), 0);
  EXPECT_TRUE(tgh::alternateGates(scene, start, goal).empty());
  for (int x = 52; x < 68; ++x)
    for (int y = 0; y < 100; ++y)
      if (y < 43 || (y >= 57 && y < 66) || y >= 90) scene.grid.cells[y*120+x] = 1;
  auto gates = tgh::alternateGates(scene, start, goal);
  ASSERT_EQ(gates.size(), 1u);
  EXPECT_NEAR(gates.front().x(), 4, 1e-6);
  EXPECT_NEAR(gates.front().y(), 2.8, .1);
  for (int x = 52; x < 68; ++x)
    for (int y = 66; y < 90; ++y) scene.grid.cells[y*120+x] = -1;
  EXPECT_TRUE(tgh::alternateGates(scene, start, goal).empty());
}

TEST(Routes, shifted_divider_and_occluded_band) {
  auto scene = corridor();
  // Near face and lower edge are observed. The hidden back of the divider
  // remains unknown. As the vehicle advances, the route midpoint moves past it.
  for (int y=0; y<100; ++y) {
    for (int x=0; x<120; ++x) {
      const bool wall = y>=90 || y<43 || (x>=52 && x<68 && y==57) ||
                        (x==52 && y>=57 && y<66);
      const bool shadow = x>52 && y>=57 && y<71;
      scene.grid.cells[y*120+x] = wall ? 1 : shadow ? -1 : 0;
    }
  }
  auto gates = alternateGates(scene, Vec(2,0), goal);
  ASSERT_EQ(gates.size(), 1u);
  EXPECT_GE(gates[0].x(), 3.2);
  EXPECT_LT(gates[0].x(), 4.8);
  EXPECT_NEAR(gates[0].y(), 3.0, .13);
  for (int y=71; y<90; ++y)
    for (int x=52; x<68; ++x) scene.grid.cells[y*120+x] = -1;
  EXPECT_TRUE(alternateGates(scene, Vec(2,0), goal).empty());
}

TEST(Routes, observation_goal_before_blocked_channel) {
  auto scene=corridor();
  auto p=observationGoal(scene,start,goal,1.5);
  ASSERT_TRUE(p);
  EXPECT_GT(p->x(),1.8);
  EXPECT_LE(p->x(),2.1);
  EXPECT_NEAR(p->y(),0.,1e-9);
  EXPECT_FALSE(observationGoal(scene,*p,goal,1.5));
  std::fill(scene.grid.cells.begin(),scene.grid.cells.end(),0);
  EXPECT_FALSE(observationGoal(scene,start,goal,1.5));
  scene.grid.cells[50*120+31]=-1;
  EXPECT_FALSE(observationGoal(scene,start,goal,1.5));
}
