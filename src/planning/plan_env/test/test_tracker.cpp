#include <gtest/gtest.h>
#include <random>
#include "plan_env/obstacle_tracker.h"

using namespace tgh;
namespace {
std::vector<Eigen::Vector3d> cloud(double x) {
  std::vector<Eigen::Vector3d> result;
  for (double y:{-.1,0.,.1})
    for(double z:{.45,.6,.75}) result.emplace_back(x,y,z);
  result.emplace_back(2,0,-.1);
  result.emplace_back(NAN,1,1);
  return result;
}
}
TEST(Tracker, track_world_cloud) {
  Tracker tr;
  int id=-1;
  for (int i=0;i<5;i++) {
    auto detections=tr.cluster(cloud(.1*i),Vec(-1+.05*i,0));
    ASSERT_EQ(detections.size(),1u);
    auto tracks=tr.update(10.+.1*i,detections);
    ASSERT_EQ(tracks.size(),1u);
    if(i==0) id=tracks[0].id;
    EXPECT_EQ(id,tracks[0].id);
    if(i==4) {
      EXPECT_NEAR(tracks[0].v.x(),1.,.2);
      EXPECT_NEAR(tracks[0].p.x(),.4,.03);
      EXPECT_DOUBLE_EQ(tracks[0].stamp,10.4);
      EXPECT_GT(tracks[0].radius,0);
      EXPECT_TRUE(tracks[0].moving);
      EXPECT_TRUE(tracks[0].trusted);
    }
  }
}
TEST(Tracker, occlusion_reacquire) {
  Tracker tr;
  for(int i=0;i<5;i++) tr.update(10.+.1*i,tr.cluster(cloud(.1*i),{-1,0}));
  auto before=tr.update(10.5,{});
  ASSERT_EQ(before.size(),1u);
  EXPECT_DOUBLE_EQ(before.front().stamp,10.4);
  EXPECT_FALSE(before.front().trusted);
  auto after=tr.update(10.6,tr.cluster(cloud(.6),{-1,0}));
  ASSERT_EQ(after.size(),1u);
  EXPECT_EQ(after[0].id,before[0].id);
  EXPECT_GT(after[0].stamp,before[0].stamp);
}

namespace {
Track approach(Tracker& tracker) {
  std::vector<Track> tracks;
  for(int i=0;i<=5;++i)
    tracks=tracker.update(1.+.1*i,tracker.cluster(cloud(2.205+.025*i),{0.,0.}));
  EXPECT_EQ(1u,tracks.size());
  EXPECT_TRUE(tracks.front().moving);
  return tracks.front();
}
}

TEST(Tracker, stopped_near_last_hit_recovers_after_association_timeout) {
  Tracker tracker;
  const Track lost=approach(tracker);
  // 0.25 m/s at the last sighting, then 1 m/s^2 braking behind the occluder.
  const auto stopped=tracker.cluster(cloud(2.33+.03125),{0.,0.});
  tracker.update(2.,{});
  for(double stamp:{2.7,2.8,3.0,3.1}) {
    if(stamp==3.0)tracker.update(2.9,{});  // Interrupted confirmation starts over.
    auto tracks=tracker.update(stamp,stopped);
    ASSERT_FALSE(tracks.empty());
    EXPECT_EQ(lost.id,tracks.front().id);
    EXPECT_TRUE(tracks.front().moving);
    EXPECT_FALSE(tracks.front().trusted);
    EXPECT_DOUBLE_EQ(lost.stamp,tracks.front().stamp);
  }
  auto tracks=tracker.update(3.2,stopped);
  ASSERT_EQ(1u,tracks.size());
  EXPECT_EQ(lost.id,tracks.front().id);
  EXPECT_DOUBLE_EQ(3.2,tracks.front().stamp);
  EXPECT_NEAR(2.36125,tracks.front().p.x(),.001);
  EXPECT_TRUE(tracks.front().v.isZero());
  EXPECT_FALSE(tracks.front().trusted);
  for(int i=1;i<=60;++i)tracks=tracker.update(3.2+.1*i,stopped);
  ASSERT_EQ(1u,tracks.size());
  EXPECT_EQ(lost.id,tracks.front().id);
  EXPECT_FALSE(tracks.front().moving);
}

TEST(Tracker, ambiguous_or_different_returns_do_not_refresh_a_lost_mover) {
  for(bool ambiguous:{true,false}) {
    Tracker tracker;
    const Track lost=approach(tracker);
    auto obs=tracker.cluster(cloud(2.33),{0.,0.});
    ASSERT_EQ(1u,obs.size());
    if(ambiguous) {
      obs.push_back(obs.front());
      obs.back().p.x()+=.04;
    } else {
      obs.front().half_size=Vec::Constant(.35);
    }
    for(int i=0;i<6;++i) {
      auto tracks=tracker.update(2.7+.1*i,obs);
      ASSERT_GE(tracks.size(),2u);
      EXPECT_EQ(lost.id,tracks.front().id);
      EXPECT_DOUBLE_EQ(lost.stamp,tracks.front().stamp);
      EXPECT_TRUE(tracks.front().moving);
      EXPECT_FALSE(tracks.front().trusted);
    }
  }
}

TEST(Tracker, active_track_keeps_its_id_when_passing_a_lost_mover) {
  Tracker tracker;
  const Track lost=approach(tracker);
  int other=0;
  for(int i=0;i<12;++i) {
    const auto tracks=tracker.update(2.7+.1*i,tracker.cluster(cloud(2.68-.05*i),{0.,0.}));
    ASSERT_EQ(2u,tracks.size());
    if(!i)other=tracks[1].id;
    EXPECT_EQ(lost.id,tracks[0].id);
    EXPECT_DOUBLE_EQ(lost.stamp,tracks[0].stamp);
    EXPECT_EQ(other,tracks[1].id);
    EXPECT_DOUBLE_EQ(2.7+.1*i,tracks[1].stamp);
  }
}

TEST(Tracker, visible_old_voxel_does_not_retire_pending_reacquisition) {
  TrackingConfig config;
  config.confirmation=1;
  Tracker tracker(config);
  auto lost=approach(tracker);
  const auto stopped=tracker.cluster(cloud(2.41),{0.,0.});
  tracker.update(2.7,stopped);
  // The old voxel is now visible, but an adjacent matching return still
  // needs another scan before the old moving track can be reinitialized.
  tracker.observeFree([](Vec p){return p.x()<2.4;});
  auto tracks=tracker.update(2.8,stopped);
  ASSERT_EQ(1u,tracks.size());
  EXPECT_EQ(lost.id,tracks.front().id);
  EXPECT_DOUBLE_EQ(2.8,tracks.front().stamp);
  EXPECT_FALSE(tracks.front().trusted);
}

TEST(Tracker, tentative_occupied) {
  Tracker tr;
  auto a=tr.update(1.,tr.cluster(cloud(2),{0,0}));
  ASSERT_EQ(a.size(),1u);
  EXPECT_FALSE(a[0].trusted);
  EXPECT_FALSE(a[0].moving);
  EXPECT_GT(a[0].radius,.1);
  EXPECT_TRUE(tr.update(1.1,{{{2.01,0},.2},{{2.02,0},.2}}).size()>=2);
}

TEST(Tracker, retire_only_after_visible_misses) {
  Tracker tr;
  for(int i=0;i<5;i++) tr.update(10.+.1*i,tr.cluster(cloud(.1*i),{-1,0}));
  for(int i=0;i<3;++i) {
    tr.update(12.+.1*i,{});
    tr.observeFree([](Vec){return false;});
  }
  EXPECT_EQ(tr.update(12.4,{}).size(),1u);
  tr.observeFree([](Vec){return true;});
  tr.observeFree([](Vec){return true;});
  EXPECT_EQ(tr.update(12.5,{}).size(),1u);
  tr.observeFree([](Vec){return true;});
  EXPECT_TRUE(tr.update(12.6,{}).empty());
}

TEST(Tracker, stop_and_restart) {
  Tracker tr;
  for(int i=0;i<5;++i) tr.update(1.+.1*i,{{{.1*i,0},.35}});
  auto stopped=tr.update(1.5,{{{.4,0},.35}});
  ASSERT_TRUE(stopped.front().moving);
  for(int i=6;i<32;++i) stopped=tr.update(1.+.1*i,{{{.4,0},.35}});
  ASSERT_FALSE(stopped.front().moving);
  auto moving=stopped;
  for(int i=1;i<=8;++i) moving=tr.update(4.1+.1*i,{{{.4+.1*i,0},.35}});
  EXPECT_TRUE(moving.front().moving);
  EXPECT_EQ(moving.front().id,stopped.front().id);
}

TEST(Tracker, occluded_wall_is_not_a_mover) {
  Tracker tr;
  // A moving occluder reveals a different part of a fixed planar wall.
  for(int k=0;k<8;++k) {
    std::vector<Eigen::Vector3d> points;
    for(int i=0;i<28;++i) points.emplace_back(10.9,1.+.08*k+.03*i,.6);
    auto tracks=tr.update(1.+.1*k,tr.cluster(points,{0,0}));
    for(const auto& t:tracks)EXPECT_FALSE(t.moving);
  }
}

TEST(Tracker, sparse_surface) {
  Tracker tr;
  for(int i=0;i<6;++i) {
    auto hits=cloud(10.9);
    for(auto& q:hits) q.y()+=i*.08;
    auto tracks=tr.update(1.+.1*i,tr.cluster(hits,Vec(1,0)));
    for (const auto& t:tracks)EXPECT_FALSE(t.moving);
  }
}

TEST(Tracker, oblique_wall_with_changing_visible_length) {
  Tracker tr;
  // A grazing view of a planar return. Its exposed length changes while
  // its world normal stays fixed, as in the blind-corner recording.
  for (int k=0;k<10;++k) {
    std::vector<Eigen::Vector3d> points;
    for (int i=0;i<=4+2*k;++i)
      points.emplace_back(10.25-.05*i, -4.+.004*std::sin(2*i+k), .6);
    auto tracks=tr.update(3.735+.1*k,tr.cluster(points,{1.+.02*k,.08}));
    ASSERT_EQ(tracks.size(),1u);
    EXPECT_FALSE(tracks[0].moving) << k;
    EXPECT_FALSE(tracks[0].trusted);
  }
  auto missing=tr.update(10.12,{});
  ASSERT_EQ(missing.size(),1u);
  EXPECT_FALSE(missing[0].moving);
}

TEST(Tracker, one_jump_is_not_three_motion_observations) {
  Tracker tr;
  for(int i=0;i<10;++i) {
    const double x=i==7?2.22:2.;
    auto tracks=tr.update(1.+.1*i,{{{x,0},.35}});
    ASSERT_EQ(tracks.size(),1u);
    EXPECT_FALSE(tracks[0].moving) << i;
  }
}

TEST(Tracker, depth_stack_moves_and_survives_missing_returns) {
  Tracker tr;
  int id=0;
  for(int i=0;i<3;++i) {
    const double x=2.15-.1*i;
    auto tracks=tr.update(1.+.1*i,
        tr.cluster({{x,.05,.35},{x+.1,.05,.55},{x+.2,.05,.8}}, {.05,.05}));
    ASSERT_EQ(tracks.size(),1u);
    id=tracks[0].id;
    EXPECT_EQ(tracks[0].moving,i==2);
  }
  const auto hidden=tr.update(8.,{});
  ASSERT_EQ(hidden.size(),1u);
  EXPECT_EQ(hidden[0].id,id);
  EXPECT_TRUE(hidden[0].moving);
  EXPECT_FALSE(hidden[0].trusted);
  EXPECT_DOUBLE_EQ(hidden[0].stamp,1.2);
}

TEST(Tracker, revealing_a_fixed_corner_preserves_static_returns) {
  Tracker tr;
  for(int k=0;k<6;++k) {
    std::vector<Eigen::Vector3d> points;
    for(int i=0;i<=8+2*k;++i) points.emplace_back(10.9,-4.+.05*i,.6);
    for(int i=1;i<=2*k;++i) points.emplace_back(10.9-.05*i,-4.,.6);
    auto tracks=tr.update(1.+.1*k,tr.cluster(points,{1.+.02*k,0}));
    ASSERT_EQ(tracks.size(),1u);
    EXPECT_FALSE(tracks.front().moving) << k;
  }
}

TEST(Tracker, translating_arc_is_not_a_planar_wall) {
  Tracker tr;
  for(int k=0;k<8;++k) {
    std::vector<Eigen::Vector3d> points;
    for(int i=-15;i<=15;++i)
      points.emplace_back(4.-.35*std::cos(.09*i),-.4+.07*k+.35*std::sin(.09*i),.6);
    auto tracks=tr.update(2.+.1*k,tr.cluster(points,{1.+.02*k,0}));
    ASSERT_EQ(tracks.size(),1u);
    if(k>=3) {
      EXPECT_TRUE(tracks.front().moving);
      EXPECT_TRUE(tracks.front().trusted);
      EXPECT_NEAR(tracks.front().v.y(),.7,.15);
    }
  }
}

namespace {
// Simulate the near side of a cylinder. As the sensor passes a wall,
// the visible arc contracts towards one limb of the stopped cylinder.
std::vector<Eigen::Vector3d> cylinder(Vec center,Vec eye,double span,int frame) {
  const Vec view=eye-center;
  const double start=std::atan2(view.y(),view.x())+1.23;
  std::vector<Eigen::Vector3d> hits;
  for(int i=0;i*.025<=span;++i) {
    const double phi=start-i*.025;
    const Vec surface=center+.35*Vec(std::cos(phi),std::sin(phi));
    const double noise=.008*std::sin(3.2*i+frame);
    Vec p=surface+noise*(surface-eye).normalized();
    hits.emplace_back(p.x(),p.y(),.6);
  }
  return hits;
}
}

TEST(Tracker, cylinder_stops_while_its_silhouette_shrinks) {
  Tracker tracker;
  int id=0;
  for(int i=0;i<=42;++i) {
    const Vec center(4.+.06*std::max(0,10-i),0.);
    const Vec eye(.8+.042*i,.04*i);
    auto hits=cylinder(center,eye,2.46-.056*std::max(0,i-10),i);
    const auto detections=tracker.cluster(hits,eye);
    ASSERT_EQ(1u,detections.size());
    const auto tracks=tracker.update(1.+.1*i,detections);
    ASSERT_EQ(1u,tracks.size()) << i;
    const auto& track=tracks.front();
    if(i==0)id=track.id;
    EXPECT_EQ(id,track.id);
    if(i==7) { EXPECT_TRUE(track.trusted); }
    if(i>=28) {
      EXPECT_LT((track.p-center).norm(),.025) << i;
      EXPECT_LT(track.v.norm(),.05) << i;
      EXPECT_FALSE(track.moving) << i;
    }
  }
  const auto missing=tracker.update(52.,{});
  ASSERT_EQ(1u,missing.size());
  EXPECT_EQ(id,missing.front().id);
  EXPECT_FALSE(missing.front().moving);
}

TEST(Tracker, curved_returns_with_an_outlier_keep_the_moving_center) {
  Tracker tracker;
  const Vec eye(1.,.4);
  for(int i=0;i<8;++i) {
    const Vec center(4.,-.4+.07*i);
    auto hits=cylinder(center,eye,1.65,i);
    hits.push_back(hits[20]+Eigen::Vector3d(-.09,.02,0.));
    auto detections=tracker.cluster(hits,eye);
    ASSERT_EQ(1u,detections.size());
    EXPECT_LT((detections[0].p-center).norm(),.02);
    auto tracks=tracker.update(2.+.1*i,detections);
    ASSERT_EQ(1u,tracks.size());
    if(i<2) { EXPECT_FALSE(tracks.front().trusted); }
    if(i>=3) { EXPECT_TRUE(tracks.front().trusted); }
  }
  auto hidden=tracker.update(8.,{});
  ASSERT_EQ(1u,hidden.size());
  EXPECT_TRUE(hidden[0].moving);
  EXPECT_FALSE(hidden[0].trusted);
  EXPECT_DOUBLE_EQ(2.7,hidden[0].stamp);
}

TEST(Tracker, grazing_wall_fragment_spans_only_a_few_lidar_rays) {
  Tracker tracker;
  // A narrow angular interval on the same wall swept by the moving sensor.
  for(int k=0;k<7;++k) {
    std::vector<Eigen::Vector3d> hits;
    for(int j=0;j<4;++j) hits.emplace_back(2.35,-2.+.06*k+.10*j,.55);
    auto tracks=tracker.update(6.+k*.1,tracker.cluster(hits,{2.25+.006*k,.95}));
    ASSERT_EQ(1u,tracks.size());
    EXPECT_FALSE(tracks.front().moving) << k;
  }
}

TEST(Tracker, sparse_wall_face_does_not_turn_a_dense_edge_into_a_cylinder) {
  Tracker tracker;
  std::vector<Eigen::Vector3d> hits;
  for(int j=0;j<=45;++j)
    hits.emplace_back(2.35+.2*j/45.,-.6+.008*std::sin(j),.6);
  hits.emplace_back(2.35,-.646,.6);
  hits.emplace_back(2.35,-.843,.6);
  auto detections=tracker.cluster(hits,{2.30,.95});
  ASSERT_EQ(1u,detections.size());
  // The vertical extent comes from the two observed wall faces.
  EXPECT_LT(detections.front().half_size.x(),.12);
  EXPECT_GT(detections.front().half_size.y(),.1);
}

TEST(Tracker, oversized_wall_cannot_take_over_a_moving_cylinder) {
  Tracker tracker;
  const Vec eye(1.,.4);
  for(int i=0;i<5;++i) {
    const Vec center(4.,-.4+.07*i);
    tracker.update(2.+.1*i,tracker.cluster(cylinder(center,eye,2.,i),eye));
  }
  // A newly revealed L-shaped wall intersects the predicted center.
  std::vector<Eigen::Vector3d> hits;
  for(int i=0;i<=10;++i)hits.emplace_back(3.9,-.55+.1*i,.6);
  for(int i=1;i<=4;++i)hits.emplace_back(3.9+.05*i,.45,.6);
  auto tracks=tracker.update(2.5,tracker.cluster(hits,eye));
  ASSERT_EQ(2u,tracks.size());
  EXPECT_TRUE(tracks[0].moving);
  EXPECT_FALSE(tracks[0].trusted);
  EXPECT_DOUBLE_EQ(2.4,tracks[0].stamp);
  EXPECT_FALSE(tracks[1].moving);
}

TEST(Tracker, noisy_cylinder_is_not_an_oversized_wall) {
  Tracker tracker;
  const Vec eye(.2,0.);
  std::mt19937 rng(19);
  std::normal_distribution<double> noise(0.,.05);
  for(int k=0;k<10;++k) {
    const Vec center(4.-.06*k,0.);
    auto surface=cylinder(center,eye,2.46,k);
    std::vector<Eigen::Vector3d> cloud;
    for(const auto& hit:surface)for(int ring=0;ring<8;++ring) {
      double x=hit.x()+noise(rng),y=hit.y()+noise(rng);
      cloud.emplace_back(x,y,.3+.1*ring);
    }
    const auto tracks=tracker.update(1.+.1*k,tracker.cluster(cloud,eye));
    ASSERT_EQ(1u,tracks.size());
    EXPECT_LT((tracks.front().p-center).norm(),.05);
    if(k>=4) {EXPECT_TRUE(tracks.front().trusted);}
  }
}

TEST(Tracker, sparse_noise_bridge_does_not_merge_a_cylinder_into_a_wall) {
  Tracker tracker;
  const Vec eye(.2,0.);
  for(int k=0;k<6;++k) {
    std::vector<Eigen::Vector3d> cloud;
    const Vec center(4.-.06*k,0.);
    for(int ring=0;ring<6;++ring) {
      auto hits=cylinder(center,eye,2.46,k+ring);
      cloud.insert(cloud.end(),hits.begin(),hits.end());
      for(int j=0;j<50;++j)cloud.emplace_back(2.8+.04*j,.77,.3+.1*ring);
    }
    cloud.emplace_back(center.x()-.1,.55,.6);
    auto detections=tracker.cluster(cloud,eye);
    ASSERT_EQ(1u,detections.size());
    EXPECT_LT((detections.front().p-center).norm(),.02);
    auto tracks=tracker.update(1.+.1*k,detections);
    ASSERT_EQ(1u,tracks.size());
    if(k>=3) {EXPECT_TRUE(tracks.front().moving);}
  }
}

TEST(Tracker, a_fast_occlusion_edge_cannot_confirm_motion) {
  Tracker tracker;
  tracker.update(1.,{{{2.,0.},.35}});
  tracker.update(1.1,{{{2.,.06},.35}});
  auto edge=tracker.update(1.2,{{{2.,.23},.35}});
  ASSERT_EQ(1u,edge.size());
  EXPECT_FALSE(edge.front().moving);
}

TEST(Tracker, a_noisy_grazing_patch_retains_occupancy_without_motion) {
  Tracker tracker;
  for(int i=0;i<4;++i) {
    std::vector<Eigen::Vector3d> hits;
    for(int j=-2;j<=2;++j) for(int k=-2;k<=2;++k)
      hits.emplace_back(2.35+.04*j,-3.4+.045*i+.04*k,.6);
    auto tracks=tracker.update(6.+.1*i,tracker.cluster(hits,{2.25,.95}));
    ASSERT_EQ(1u,tracks.size());
    EXPECT_FALSE(tracks.front().moving);
  }
}
