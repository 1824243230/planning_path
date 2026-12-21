#include <gtest/gtest.h>
#include "plan_env/dynamic_scene.h"
using namespace tgh;

TEST(Scene, snapshot_health) {
  SceneStore store;
  Grid grid{2, 2, .1, Vec::Zero(), {0,0,1,-1}};
  ASSERT_TRUE(store.accept(12.,12.));
  store.publish(12., grid, {});
  auto previous=store.get(12.01,.3);
  ASSERT_TRUE(previous);
  EXPECT_TRUE(previous->tracks.empty());
  EXPECT_FALSE(store.accept(12.,12.03));
  EXPECT_FALSE(store.accept(11.9,12.05));
  EXPECT_FALSE(store.accept(12.2,12.1));
  EXPECT_FALSE(store.get(13.,.3));
  EXPECT_FALSE(store.get(.1,.3));
  EXPECT_FALSE(store.get(12.01,.3));
  ASSERT_TRUE(store.accept(1.,1.));
  grid.cells[0]=1;
  store.publish(1.,grid,{});
  EXPECT_EQ(previous->grid.at(0,0),0);
  EXPECT_EQ(store.get(1.,.2)->grid.at(0,0),1);
  EXPECT_GT(store.get(1.,.2)->version,previous->version);
  EXPECT_EQ(grid.at(-1,0),-1);
  EXPECT_EQ(grid.at(2,1),-1);
}
