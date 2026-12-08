#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <limits>
#include <unistd.h>
#include "executors/gimbal_pose_resolver.hpp"

using namespace inspection_task_hub;

TEST(GimbalPose, RequiresFreshWorldHorizonPoseAndNormalizesQuaternion) {
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "world";
  odom.child_frame_id = "horizon";
  odom.pose.pose.position.x = 17;
  odom.pose.pose.orientation.w = 2;
  const auto pose = validated_gimbal_pose(odom, .1, .1, 1);
  EXPECT_DOUBLE_EQ(pose.position.x, 17);
  EXPECT_DOUBLE_EQ(pose.orientation.w, 1);
  EXPECT_THROW(validated_gimbal_pose(odom, 2, .1, 1), std::runtime_error);
  EXPECT_THROW(validated_gimbal_pose(odom, .1, 2, 1), std::runtime_error);
  EXPECT_THROW(validated_gimbal_pose(odom, .1, -.2, 1), std::runtime_error);
  odom.header.frame_id = "map_000";
  EXPECT_THROW(validated_gimbal_pose(odom, .1, .1, 1), std::runtime_error);
  odom.header.frame_id = "world";
  odom.pose.pose.orientation.w = 0;
  EXPECT_THROW(validated_gimbal_pose(odom, .1, .1, 1), std::runtime_error);
  odom.pose.pose.orientation.w = 1;
  odom.pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(validated_gimbal_pose(odom, .1, .1, 1), std::runtime_error);
}

TEST(GimbalTarget, UsesNavigationTranslationGraphAndRejectsUnknownOrConflictingFrames) {
  const auto path = std::filesystem::temp_directory_path() /
      ("gimbal_relations_" + std::to_string(::getpid()) + ".csv");
  geometry_msgs::msg::Point target;
  target.x = 1; target.y = 2; target.z = 3;
  EXPECT_DOUBLE_EQ(gimbal_target_in_world(target, "world", "").x, 1);
  EXPECT_DOUBLE_EQ(gimbal_target_in_world(target, "ROOT", "").x, 1);
  EXPECT_THROW(gimbal_target_in_world(target, "map_a", ""), std::runtime_error);
  std::ofstream(path) << "from_map,to_map,dx,dy\nROOT,map_a,10,-20\nmap_b,map_a,-4,-5\n";
  auto world = gimbal_target_in_world(target, "map_b", path.string());
  EXPECT_DOUBLE_EQ(world.x, 15);
  EXPECT_DOUBLE_EQ(world.y, -13);
  EXPECT_DOUBLE_EQ(world.z, 3);
  EXPECT_THROW(gimbal_target_in_world(target, "missing", path.string()), std::runtime_error);
  std::ofstream(path, std::ios::app) << "ROOT,map_b,0,0\n";
  EXPECT_THROW(gimbal_target_in_world(target, "map_b", path.string()), std::runtime_error);
  std::ofstream(path) << "from_map,to_map,dx,dy\nROOT,map_a,10junk,-20\n";
  EXPECT_THROW(gimbal_target_in_world(target, "map_a", path.string()), std::runtime_error);
  std::ofstream(path) << "from_map,to_map,dx,dy\nROOT,map_a,10,-20\nx,y,1,2\n";
  EXPECT_THROW(gimbal_target_in_world(target, "map_a", path.string()), std::runtime_error);
  std::filesystem::remove(path);
}
