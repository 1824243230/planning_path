#include "control_fixture.h"

TEST_F(Control, no_early_start) {
  tick(11.90);
  tick(11.95);
  submit(line(1, 12.0));
  tick(11.97);
  tick(11.99);
  EXPECT_TRUE(ids.empty());
  ASSERT_FALSE(commands.empty());
  for (const auto& cmd : commands)
    EXPECT_LE(cmd.a, 0.0);
  tick(12.0);
  tick(12.02);
  ASSERT_EQ(ids, (std::vector<int64_t>{1}));
  EXPECT_GT(commands.back().a, 0.0);
  submit(line(2, 12.10));
  tick(12.06);
  EXPECT_EQ(ids, (std::vector<int64_t>{1}));
  tick(12.10);
  EXPECT_EQ(ids, (std::vector<int64_t>{1, 2}));
}

TEST_F(Control, reject_stale_motion) {
  tick(13.00);
  invalidate(8);
  for (int id : {7, 8, 9}) {
    submit(line(id, id == 9 ? 9.0 : 13.0));
    tick(13.01 + 0.02 * (id - 7));
    ASSERT_FALSE(commands.empty());
    EXPECT_LE(commands.back().a, 0.0);
  }
  EXPECT_TRUE(ids.empty());
  submit(line(10, 13.1));
  tick(13.10);
  ASSERT_EQ(ids, (std::vector<int64_t>{10}));
  EXPECT_GT(commands.back().a, 0.0);
  submit(line(11, 13.2));
  reset.publish(std_msgs::Empty());
  pump();
  submit(line(11, 13.2));
  tick(13.21);
  EXPECT_LE(commands.back().a, 0.0);
  EXPECT_EQ(ids, (std::vector<int64_t>{10}));
  auto jump = line(12, 13.25);
  for (auto& pt : jump.pos_pts) pt.y = 2;
  submit(jump);
  tick(13.26);
  EXPECT_LE(commands.back().a, 0.0);
  EXPECT_EQ(ids, (std::vector<int64_t>{10}));
  auto corrupt = line(13, 13.3);
  corrupt.yaw_pts.clear();
  submit(corrupt);
  tick(13.31);
  EXPECT_LE(commands.back().a, 0.0);
  EXPECT_EQ(ids, (std::vector<int64_t>{10}));
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "control");
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
