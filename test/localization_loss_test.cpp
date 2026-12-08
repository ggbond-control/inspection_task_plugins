#include <gtest/gtest.h>
#include "monitoring/localization_loss_monitor.hpp"
using namespace inspection_task_plugins;

class LocalizationLossTest : public ::testing::Test {
 protected:
  LocalizationLossMonitor monitor;
  uint64_t seq = 0;
  diagnostic_msgs::msg::DiagnosticArray message(double time, const std::string& mode = "3",
      const std::string& reason = "tracking_failed", const std::string& source = "slam") {
    diagnostic_msgs::msg::DiagnosticArray msg;
    const int64_t ns = static_cast<int64_t>((1000.0 + time) * 1e9);
    msg.header.stamp.sec = ns / 1000000000LL;
    msg.header.stamp.nanosec = ns % 1000000000LL;
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "localization/navigation_health";
    for (const auto& pair : std::map<std::string, std::string>{
        {"schema_version", "1"}, {"mode", mode}, {"reason", reason},
        {"source_instance", source}, {"sequence", std::to_string(++seq)}, {"state_id", "1"}}) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = pair.first; kv.value = pair.second; status.values.push_back(kv);
    }
    msg.status.push_back(status);
    return msg;
  }
  std::optional<std::string> feed(double time, const std::string& mode = "3",
      const std::string& reason = "tracking_failed", const std::string& source = "slam",
      const std::string& route = "route1") {
    return monitor.observe(message(time, mode, reason, source),
                           static_cast<int64_t>((1000.0 + time) * 1e9), time, route);
  }
};

TEST_F(LocalizationLossTest, RequiresTwoSecondsAndNewExecutionStartsItsOwnWindow) {
  for (int i = 0; i < 20; ++i) EXPECT_FALSE(feed(i * .1));
  EXPECT_TRUE(feed(2.));
  EXPECT_FALSE(feed(2.1, "3", "tracking_failed", "slam", "route2"));
  for (int i = 22; i < 41; ++i) EXPECT_FALSE(feed(i * .1, "3", "tracking_failed", "slam", "route2"));
  EXPECT_TRUE(feed(4.2, "3", "tracking_failed", "slam", "route2"));
}

TEST_F(LocalizationLossTest, RecoveryRtkResetAndTimeoutBreakConfirmation) {
  for (const auto& stop : std::vector<std::pair<std::string, std::string>>{
      {"1", "lidar_ok"}, {"2", "rtk_takeover"}, {"0", "initializing"},
      {"3", "localization_reset"}, {"3", "processing_timeout"}, {"3", "scan_stamp_stale"}}) {
    monitor = LocalizationLossMonitor();
    for (int i = 0; i < 19; ++i) EXPECT_FALSE(feed(i * .1));
    EXPECT_FALSE(feed(1.9, stop.first, stop.second));
    for (int i = 20; i < 40; ++i) EXPECT_FALSE(feed(i * .1));
    EXPECT_TRUE(feed(4.1));
  }
}

TEST_F(LocalizationLossTest, GapsAndSourceChangesBreakConfirmationAndOldSourcesAreIgnored) {
  for (int i = 0; i < 19; ++i) EXPECT_FALSE(feed(i * .1));
  EXPECT_FALSE(feed(2.4));  // >0.5s gap
  EXPECT_FALSE(feed(2.5, "3", "tracking_failed", "new"));
  EXPECT_FALSE(feed(2.6));  // retired source
  for (int i = 27; i < 45; ++i) EXPECT_FALSE(feed(i * .1, "3", "tracking_failed", "new"));
  EXPECT_TRUE(feed(4.6, "3", "tracking_failed", "new"));
}

TEST_F(LocalizationLossTest, ReplayedStaleMalformedAndDuplicateReportsCannotConfirmLoss) {
  auto msg = message(0.);
  EXPECT_FALSE(monitor.observe(msg, 1000000000000LL, 0., "route1"));
  EXPECT_FALSE(monitor.observe(msg, 1000000000000LL, 2.1, "route1")); // replay
  EXPECT_FALSE(monitor.observe(message(0.), 1003000000000LL, 3., "route1")); // stale
  msg = message(3.1); msg.status.push_back(msg.status.front());
  EXPECT_FALSE(monitor.observe(msg, 1003100000000LL, 3.1, "route1"));
  msg = message(3.2); msg.status[0].values.push_back(msg.status[0].values.front());
  EXPECT_FALSE(monitor.observe(msg, 1003200000000LL, 3.2, "route1"));
  EXPECT_FALSE(feed(3.3)); // stale/replays did not bridge the gap
}

TEST_F(LocalizationLossTest, ConfiguredTimeoutLimitsReportAgeAndContinuity) {
  monitor = LocalizationLossMonitor(0.25);
  for (int i = 0; i < 20; ++i) EXPECT_FALSE(feed(i * 0.1));
  EXPECT_FALSE(feed(2.2));  // The 0.3s gap restarts confirmation.
  for (int i = 23; i < 42; ++i) EXPECT_FALSE(feed(i * 0.1));
  EXPECT_FALSE(monitor.observe(message(3.9), 1004200000000LL, 4.2, "route1"));
  EXPECT_TRUE(feed(4.3));
}
