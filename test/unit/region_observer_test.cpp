#include "traffic/region_observer.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

using inspection_task_hub::RegionObserver;
using namespace std::chrono_literals;

class RegionObserverTest : public ::testing::Test {
 protected:
  std::filesystem::path root;
  RegionObserver observer;
  RegionObserver::Clock::time_point time = RegionObserver::Clock::now();
  void SetUp() override {
    root =
        std::filesystem::temp_directory_path() /
        ("region-observer-" + std::to_string(time.time_since_epoch().count()));
    std::filesystem::create_directories(root);
    write(
        R"({"corridors":[{"id":"lane","map_id":"map_001","polygon":[[0,0],[2,0],[2,2],[0,2]]}]})");
    observer.configure(root.string());
  }
  void TearDown() override { std::filesystem::remove_all(root); }
  void write(const std::string& data) {
    std::ofstream(root / "map_regions.json") << data;
  }
  void sample(double x, double y, int count = 1,
              const std::string& map = "map_001") {
    while (count--) {
      time += 100ms;
      observer.observe(map, x, y, time);
    }
  }
  bool inside() { return observer.snapshot(true)["regions"]["lane"]; }
  bool valid() { return observer.snapshot(true)["valid"]; }
};

TEST_F(RegionObserverTest, SymmetricThreeSamplesWithoutRoute) {
  sample(1, 1, 2);
  EXPECT_FALSE(valid());
  sample(1, 1);
  EXPECT_TRUE(valid());
  EXPECT_TRUE(inside());
  sample(-1, 1, 2);
  EXPECT_TRUE(inside());
  sample(-1, 1);
  EXPECT_FALSE(inside());
  sample(1, 1, 3);
  EXPECT_TRUE(inside());
}
TEST_F(RegionObserverTest, JitterAndBoundaryKeepConfirmedMembership) {
  sample(-1, 1, 3);
  for (int i = 0; i < 8; ++i) {
    sample(1, 1, 2);
    sample(-1, 1);
  }
  EXPECT_FALSE(inside());
  sample(1, 1, 2);
  sample(0, 1);
  sample(1, 1, 2);
  EXPECT_FALSE(inside());
  sample(1, 1);
  EXPECT_TRUE(inside());
  sample(2, 1, 3);
  EXPECT_TRUE(inside());
  EXPECT_TRUE(valid());
}
TEST_F(RegionObserverTest, RepeatedPublicationIsNotNewSample) {
  sample(1, 1);
  for (int i = 0; i < 10; ++i) observer.observe("map_001", 1, 1, time);
  EXPECT_FALSE(valid());
  sample(1, 1, 2);
  EXPECT_TRUE(valid());
}
TEST_F(RegionObserverTest, GapRecoversAfterThreeFreshSamples) {
  sample(1, 1, 3);
  time += 1s;
  sample(-1, 1, 2);
  EXPECT_FALSE(valid());
  EXPECT_TRUE(inside());
  sample(-1, 1);
  EXPECT_TRUE(valid());
  EXPECT_FALSE(inside());
  observer.invalidate();
  EXPECT_FALSE(valid());
  sample(1, 1, 2);
  EXPECT_FALSE(valid());
  sample(1, 1);
  EXPECT_TRUE(valid());
}
TEST_F(RegionObserverTest, MapChangeRestartsBothDirections) {
  sample(1, 1, 3);
  sample(1, 1, 2, "map_002");
  EXPECT_TRUE(valid());
  EXPECT_TRUE(inside());
  sample(1, 1, 1, "map_002");
  EXPECT_TRUE(valid());
  EXPECT_FALSE(inside());
  sample(1, 1);
  EXPECT_TRUE(valid());
  EXPECT_FALSE(inside());
  sample(1, 1, 2);
  EXPECT_TRUE(inside());
}
TEST_F(RegionObserverTest, FreshMapChangeOutsideDoesNotInvalidateObservation) {
  sample(-1, 1, 3);
  const auto generation = observer.snapshot(true)["generation"];
  for (const auto* map : {"map_002", "map_003", "map_001"}) {
    sample(-1, 1, 1, map);
    EXPECT_TRUE(valid());
    EXPECT_FALSE(inside());
    EXPECT_EQ(observer.snapshot(true)["generation"], generation);
  }
}
TEST_F(RegionObserverTest, MapChangeDoesNotHideGapOrExplicitInvalidation) {
  sample(1, 1, 3);
  time += 1s;
  sample(1, 1, 2, "map_002");
  EXPECT_FALSE(valid());
  EXPECT_TRUE(inside());
  sample(1, 1, 1, "map_002");
  EXPECT_TRUE(valid());
  EXPECT_FALSE(inside());
  observer.invalidate();
  sample(1, 1, 2);
  EXPECT_FALSE(valid());
  sample(1, 1);
  EXPECT_TRUE(valid());
  EXPECT_TRUE(inside());
}
TEST_F(RegionObserverTest, MissingPoseNeverClearsConfirmedOccupancy) {
  sample(1, 1, 3);
  observer.invalidate();
  EXPECT_FALSE(observer.snapshot(false)["valid"].get<bool>());
  EXPECT_TRUE(inside());
}
TEST_F(RegionObserverTest, ChangedAnnotationInvalidatesObservation) {
  sample(1, 1, 3);
  const auto before = observer.snapshot(true)["generation"];
  write(
      R"({"maps":{},"corridors":[{"id":"lane","map_id":"map_001","polygon":[[0,0],[3,0],[3,3],[0,3]]}]})");
  observer.configure(root.string());
  EXPECT_FALSE(valid());
  EXPECT_GT(observer.snapshot(true)["generation"], before);
  sample(1, 1, 3);
  EXPECT_TRUE(inside());
}
TEST_F(RegionObserverTest, OptionalFileAndInvalidConfigurationDiffer) {
  std::filesystem::remove(root / "map_regions.json");
  observer.configure(root.string());
  sample(1, 1);
  EXPECT_TRUE(valid());
  EXPECT_TRUE(observer.snapshot(true)["regions"].empty());
  write("null");
  EXPECT_THROW(observer.configure(root.string()), std::exception);
  EXPECT_THROW(observer.configure((root / "missing").string()), std::exception);
}
TEST_F(RegionObserverTest, AnySideAndVertexAreObserved) {
  sample(-1, 1, 3);
  sample(1, 1, 3);
  EXPECT_TRUE(inside());
  sample(3, 3, 3);
  EXPECT_FALSE(inside());
}
