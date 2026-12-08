#include "platform/inspection_report_manager.hpp"

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include <gtest/gtest.h>
#include <json/json.h>

namespace inspection_task_hub {

TEST(InspectionReportManagerTest, GeneratesReportAndCopiesAlarmMedia) {
  const auto root = std::filesystem::temp_directory_path() / "inspection_report_manager_test";
  std::filesystem::remove_all(root);
  std::filesystem::create_directories(root);
  const auto image = root / "alarm.jpg";
  std::ofstream(image) << "fake-image";
  const auto routine_image = root / "routine.jpg";
  std::ofstream(routine_image) << "routine-image";
  const auto algorithm_image = root / "algorithm-result.jpg";
  std::ofstream(algorithm_image) << "algorithm-image";

  RouteDef route;
  route.route_name = "report-test";
  WaypointDef wp1;
  wp1.waypoint_id = 1;
  wp1.frame_id = "company2";
  WaypointDef wp2;
  wp2.waypoint_id = 2;
  wp2.frame_id = "company2";
  route.waypoints = {wp1, wp2};

  InspectionReportManager manager;
  manager.configure(true, root.string(), "常规巡检", "x30-test", 22.4, "Wh", true);
  ASSERT_TRUE(manager.begin_route("route.yaml", route, "001", 90));
  manager.record_event(
      "move.complete", "导航完成", "info",
      {{"frame_id", "company2"}, {"waypoint_id", "1"}, {"pos_x", "1.0"},
       {"pos_y", "2.0"}, {"pos_z", "0.0"}});
  manager.record_event(
      "photo.complete", "拍照完成", "info",
      {{"frame_id", "company2"}, {"waypoint_id", "1"},
       {"media_urls", "[\"" + routine_image.string() + "\"]"}});
  manager.record_event(
      "alert.temperature", "温度异常告警", "alert",
      {{"frame_id", "company2"}, {"waypoint_id", "1"}, {"pos_x", "1.2"},
       {"pos_y", "2.3"}, {"pos_z", "0.0"}, {"message", "温度过高"},
       {"media_urls", "[\"" + image.string() + "\"]"}});
  manager.record_event(
      "alert.algorithm.results", "算法结果", "alert",
      {{"frame_id", "company2"}, {"waypoint_id", "1"}, {"pos_x", "1.2"},
       {"pos_y", "2.3"}, {"pos_z", "0.0"}, {"algorithm_code", "cableDamageDetect"},
       {"source_image_url", "http://algorithm/images/result.jpg"},
       {"media_urls", "[\"" + algorithm_image.string() + "\"]"}});
  manager.record_event(
      "algorithm.result", "算法结果", "info",
      {{"frame_id", "company2"}, {"waypoint_id", "1"}, {"pos_x", "1.2"},
       {"pos_y", "2.3"}, {"pos_z", "0.0"}, {"algorithm_code", "cableDamageDetect"},
       {"exist_exception", "0"},
       {"media_urls", "[\"" + algorithm_image.string() + "\"]"}});
  manager.finish_route(RouteStateEnum::COMPLETED, 80);

  const auto report_dir = std::filesystem::path(manager.report_directory());
  EXPECT_TRUE(std::filesystem::exists(report_dir / "events.jsonl"));
  EXPECT_TRUE(std::filesystem::exists(report_dir / "summary.json"));
  Json::Value summary;
  Json::CharReaderBuilder json_builder;
  std::string json_error;
  std::ifstream summary_stream(report_dir / "summary.json");
  ASSERT_TRUE(Json::parseFromStream(
      json_builder, summary_stream, &summary, &json_error)) << json_error;
  EXPECT_EQ(summary["state"].asString(), "COMPLETED");
  EXPECT_EQ(summary["waypoint_total"].asUInt(), 2U);
  EXPECT_EQ(summary["waypoint_reached"].asUInt(), 1U);
  EXPECT_EQ(summary["alarm_count"].asUInt(), 2U);
  EXPECT_EQ(summary["battery_drop_percent"].asInt(), 10);
  EXPECT_DOUBLE_EQ(summary["battery_capacity"].asDouble(), 22.4);
  EXPECT_EQ(summary["battery_capacity_unit"].asString(), "Wh");

  size_t markdown_count = 0;
  std::filesystem::path markdown_path;
  for (const auto& entry : std::filesystem::directory_iterator(report_dir)) {
    if (entry.path().extension() == ".md") {
      ++markdown_count;
      markdown_path = entry.path();
    }
  }
  EXPECT_EQ(markdown_count, 1U);
  EXPECT_FALSE(std::filesystem::exists(report_dir / "media"));
  size_t copied_image_count = 0;
  for (const auto& entry : std::filesystem::directory_iterator(report_dir)) {
    if (entry.path().extension() == ".jpg") ++copied_image_count;
  }
  EXPECT_EQ(copied_image_count, 4U);
  std::ifstream markdown_stream(markdown_path);
  std::ostringstream markdown;
  markdown << markdown_stream.rdbuf();
  EXPECT_NE(markdown.str().find("x30-test"), std::string::npos);
  EXPECT_NE(markdown.str().find("温度异常"), std::string::npos);
  EXPECT_NE(markdown.str().find("## 5. 事件明细"), std::string::npos);
  EXPECT_EQ(markdown.str().find("异常事件明细"), std::string::npos);
  EXPECT_EQ(markdown.str().find("图片事件明细"), std::string::npos);
  EXPECT_NE(markdown.str().find("| 电缆破损 | 1 | 50.0% |"), std::string::npos);
  EXPECT_NE(markdown.str().find("22.40 Wh"), std::string::npos);
  EXPECT_NE(markdown.str().find("2.24 Wh"), std::string::npos);
  EXPECT_NE(
      markdown.str().find(
          "event_0002_alerttemperature.jpg<br><img "
          "src=\"event_0002_alerttemperature.jpg\" "
          "alt=\"温度异常告警 1\" width=\"240\" />"),
      std::string::npos);
  EXPECT_NE(
      markdown.str().find(
          "event_0003_alertalgorithmresults.jpg<br><img "
          "src=\"event_0003_alertalgorithmresults.jpg\" "
          "alt=\"算法结果 1\" width=\"240\" />"),
      std::string::npos);
  EXPECT_NE(
      markdown.str().find(
          "事件类型：电缆破损 | 正常 | event_0004_algorithmresult.jpg<br><img "
          "src=\"event_0004_algorithmresult.jpg\""),
      std::string::npos);
  EXPECT_NE(
      markdown.str().find(
          "| 1 | "),
      std::string::npos);
  EXPECT_NE(
      markdown.str().find(
          "地图/子地图：company2；点位：1；坐标：(1.0, 2.0, 0.0)；事件类型：拍照完成 | 正常 | "
          "event_0001_photocomplete.jpg<br><img "
          "src=\"event_0001_photocomplete.jpg\""),
      std::string::npos);
  EXPECT_NE(
      markdown.str().find(
          "地图/子地图：company2；点位：1；坐标：(1.2, 2.3, 0.0)；事件类型：温度异常 | 异常 | "
          "event_0002_alerttemperature.jpg<br><img "
          "src=\"event_0002_alerttemperature.jpg\""),
      std::string::npos);
  EXPECT_EQ(markdown.str().find("### 6.2"), std::string::npos);
  EXPECT_EQ(markdown.str().find("!["), std::string::npos);
  EXPECT_EQ(markdown.str().find("[查看图片]"), std::string::npos);
  std::filesystem::remove_all(root);
}

TEST(InspectionReportManagerTest, RejectsPhotoBoundToPreviousReport) {
  const auto root = std::filesystem::temp_directory_path() / "inspection_obstacle_session_test";
  std::filesystem::remove_all(root);
  InspectionReportManager manager;
  manager.configure(true, root.string(), "巡检", "test", 0.0, "Wh", true);
  RouteDef route;
  route.route_name = "obstacle";
  ASSERT_TRUE(manager.begin_route("route.yaml", route, "first", 90));
  const auto first = manager.report_directory();
  manager.finish_route(RouteStateEnum::CANCELLED, 90);
  ASSERT_TRUE(manager.begin_route("route.yaml", route, "second", 90));
  ASSERT_NE(first, manager.report_directory());
  manager.record_event("obstacle.snapshot", "迟到照片", "info", {},
                       std::chrono::system_clock::now(), first);
  manager.record_event("obstacle.start", "当前障碍", "info", {},
                       std::chrono::system_clock::now(), manager.report_directory());
  manager.finish_route(RouteStateEnum::COMPLETED, 90);
  std::ifstream file(std::filesystem::path(manager.report_directory()) / "events.jsonl");
  std::ostringstream contents;
  contents << file.rdbuf();
  EXPECT_EQ(contents.str().find("obstacle.snapshot"), std::string::npos);
  EXPECT_NE(contents.str().find("obstacle.start"), std::string::npos);
  std::filesystem::remove_all(root);
}

}  // namespace inspection_task_hub
