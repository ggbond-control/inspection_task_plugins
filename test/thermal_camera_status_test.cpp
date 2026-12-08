#include "monitoring/thermal_camera_status.hpp"

#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>

namespace inspection_task_hub {
namespace {

using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;

void set(DiagnosticStatus& status, const std::string& key, const std::string& value) {
  status.values.erase(std::remove_if(status.values.begin(), status.values.end(),
      [&](const auto& item) { return item.key == key; }), status.values.end());
  status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key(key).set__value(value));
}

DiagnosticStatus alarm() {
  DiagnosticStatus status;
  status.level = DiagnosticStatus::ERROR;
  set(status, "alarm_active", "true");
  set(status, "alarm_type", "thermal_alarm");
  set(status, "temperature_c", "80");
  set(status, "alarm_level", "1");
  set(status, "alarm_rule_code", "0");
  set(status, "rule_temperature_c", "60");
  set(status, "alarm_rule_temperature_c", "70");
  return status;
}

ThermalCameraStatus parse(const DiagnosticStatus& message) {
  ThermalCameraStatus status;
  EXPECT_TRUE(parse_thermal_camera_status(message, &status));
  return status;
}

TEST(ThermalCameraStatus, LegacyDuplicateUsesAlarmValue) {
  for (const auto& realtime : {"25", ""}) {
    auto message = alarm();
    message.values.insert(message.values.begin(),
        diagnostic_msgs::msg::KeyValue().set__key("temperature_c").set__value(realtime));
    const auto status = parse(message);
    ASSERT_TRUE(status.alarm_measurement);
    EXPECT_DOUBLE_EQ(status.alarm_measurement->value_c, 80);
    EXPECT_DOUBLE_EQ(status.alarm_measurement->threshold_c, 70);
    EXPECT_EQ(status.alarm_measurement->direction, "high");
    EXPECT_EQ(thermal_alarm_message(*status.alarm_measurement), "温度过高");
  }
}

TEST(ThermalCameraStatus, ExplicitAlarmValueWinsOverRealtime) {
  auto message = alarm();
  set(message, "temperature_c", "25");
  set(message, "alarm_temperature_c", "80");
  const auto status = parse(message);
  ASSERT_TRUE(status.alarm_measurement);
  EXPECT_DOUBLE_EQ(status.alarm_measurement->value_c, 80);
}

TEST(ThermalCameraStatus, SelectsThresholdByAlarmLevel) {
  auto message = alarm();
  set(message, "alarm_level", "0");
  auto status = parse(message);
  ASSERT_TRUE(status.alarm_measurement);
  EXPECT_DOUBLE_EQ(status.alarm_measurement->threshold_c, 60);
  set(message, "alarm_level", "1");
  status = parse(message);
  ASSERT_TRUE(status.alarm_measurement);
  EXPECT_DOUBLE_EQ(status.alarm_measurement->threshold_c, 70);
  set(message, "alarm_rule_temperature_c", "");
  EXPECT_FALSE(parse(message).alarm_measurement);  // Never fall back to prewarning.
}

TEST(ThermalCameraStatus, ZeroAndNegativeThresholdsAreValid) {
  auto message = alarm();
  set(message, "alarm_rule_code", "1");
  set(message, "temperature_c", "-5");
  for (const auto& threshold : {"0", "-3"}) {
    set(message, "alarm_rule_temperature_c", threshold);
    const auto status = parse(message);
    ASSERT_TRUE(status.alarm_measurement);
    EXPECT_EQ(status.alarm_measurement->direction, "low");
    EXPECT_EQ(thermal_alarm_message(*status.alarm_measurement), "温度过低");
  }
}

TEST(ThermalCameraStatus, DirectionUsesDeviceRuleEvenWhenValuesSuggestOtherwise) {
  auto message = alarm();
  set(message, "temperature_c", "25");
  const auto status = parse(message);
  ASSERT_TRUE(status.alarm_measurement);
  EXPECT_EQ(status.alarm_measurement->direction, "high");
}

TEST(ThermalCameraStatus, InvalidNumbersNeverBecomeZero) {
  for (const auto& field : {"temperature_c", "alarm_rule_temperature_c"}) {
    for (const auto& value : {"", "bad", "nan", "inf", "-inf", "80C", "1e999"}) {
      auto message = alarm();
      set(message, field, value);
      const auto status = parse(message);
      EXPECT_FALSE(status.alarm_measurement) << field << '=' << value;
      EXPECT_FALSE(status.alarm_measurement_error.empty());
      if (std::string(field) == "temperature_c") {
        EXPECT_TRUE(std::isnan(status.temperature_c));
      }
    }
  }
}

TEST(ThermalCameraStatus, MissingRequiredFieldsRejectMeasurement) {
  for (const auto& key : {"temperature_c", "alarm_level", "alarm_rule_code", "alarm_rule_temperature_c"}) {
    auto message = alarm();
    message.values.erase(std::remove_if(message.values.begin(), message.values.end(),
        [&](const auto& value) { return value.key == key; }), message.values.end());
    EXPECT_FALSE(parse(message).alarm_measurement) << key;
  }
}

TEST(ThermalCameraStatus, InvalidExplicitValueDoesNotFallBackToRealtime) {
  auto message = alarm();
  set(message, "alarm_temperature_c", "nan");
  EXPECT_FALSE(parse(message).alarm_measurement);
}

TEST(ThermalCameraStatus, InvalidLastDuplicateDoesNotReuseEarlierValue) {
  auto message = alarm();
  message.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("temperature_c").set__value(""));
  EXPECT_FALSE(parse(message).alarm_measurement);
}

TEST(ThermalCameraStatus, RejectsUnknownRuleAndLevel) {
  for (const auto& key : {"alarm_rule_code", "alarm_level"}) {
    for (const auto& value : {"-1", "2", "1x", ""}) {
      auto message = alarm();
      set(message, key, value);
      EXPECT_FALSE(parse(message).alarm_measurement) << key << '=' << value;
    }
  }
}

TEST(ThermalCameraStatus, ReusedOutputDoesNotRetainOldValues) {
  ThermalCameraStatus status;
  ASSERT_TRUE(parse_thermal_camera_status(alarm(), &status));
  ASSERT_TRUE(status.alarm_measurement);
  ASSERT_TRUE(parse_thermal_camera_status(DiagnosticStatus{}, &status));
  EXPECT_TRUE(std::isnan(status.temperature_c));
  EXPECT_TRUE(std::isnan(status.rule_temperature_c));
  EXPECT_FALSE(status.alarm_measurement);
  EXPECT_FALSE(status.alarm_active);
}

TEST(ThermalCameraStatus, TemperatureDifferenceUsesDifferenceFields) {
  auto message = alarm();
  set(message, "alarm_type", "thermal_diff_alarm");
  set(message, "temperature_diff_c", "12");
  set(message, "rule_temperature_diff_c", "8");
  const auto status = parse(message);
  ASSERT_TRUE(status.alarm_measurement);
  EXPECT_DOUBLE_EQ(status.alarm_measurement->value_c, 12);
  EXPECT_DOUBLE_EQ(status.alarm_measurement->threshold_c, 8);
  EXPECT_EQ(status.alarm_measurement->metric, "temperature_diff");
  EXPECT_EQ(thermal_alarm_message(*status.alarm_measurement), "温差过大");
}

TEST(ThermalCameraStatus, RegionalAlarmUsesDeltaAndRegionalThreshold) {
  auto message = alarm();
  set(message, "alarm_type", "thermal_regional_alarm");
  set(message, "regional_delta_c", "15");
  set(message, "regional_threshold_c", "8");
  const auto status = parse(message);
  ASSERT_TRUE(status.alarm_measurement);
  EXPECT_DOUBLE_EQ(status.alarm_measurement->value_c, 15);
  EXPECT_DOUBLE_EQ(status.alarm_measurement->threshold_c, 8);
  EXPECT_EQ(status.alarm_measurement->direction, "high");
  set(message, "regional_delta_c", "");
  EXPECT_FALSE(parse(message).alarm_measurement);
}

TEST(ThermalCameraStatus, TestAlarmDoesNotInventMeasurement) {
  auto message = alarm();
  set(message, "alarm_type", "thermal_camera_test_alarm");
  const auto status = parse(message);
  EXPECT_TRUE(status.alarm_active);
  EXPECT_FALSE(status.alarm_measurement);
  EXPECT_TRUE(status.alarm_measurement_error.empty());
}

TEST(ThermalCameraStatus, SelectedRegionUsesTargetTemperatureAndRejectsInvalidData) {
  auto message = alarm();
  set(message, "thermal_alarm_mode", "selected_region_threshold");
  set(message, "thermal_config_token", "task_2");
  set(message, "alarm_type", "thermal_selected_region_alarm");
  set(message, "selected_region_id", "2");
  set(message, "selected_region_valid", "true");
  set(message, "selected_region_max_temperature_c", "65");
  set(message, "selected_region_threshold_c", "60");
  set(message, "temperature_c", "100");  // whole-image value is not the target
  ThermalCameraStatus status;
  ASSERT_TRUE(parse_thermal_camera_status(message, &status));
  ASSERT_TRUE(status.alarm_measurement);
  EXPECT_DOUBLE_EQ(status.temperature_c, 65);
  EXPECT_DOUBLE_EQ(status.alarm_measurement->value_c, 65);
  EXPECT_EQ(status.alarm_measurement->region_id, 2);
  EXPECT_EQ(thermal_alarm_message(*status.alarm_measurement), "区域 2 温度过高");
  set(message, "selected_region_valid", "false");
  ASSERT_TRUE(parse_thermal_camera_status(message, &status));
  EXPECT_FALSE(status.alarm_measurement);
  EXPECT_FALSE(std::isfinite(status.temperature_c));
  set(message, "selected_region_valid", "true");
  set(message, "selected_region_max_temperature_c", "nan");
  ASSERT_TRUE(parse_thermal_camera_status(message, &status));
  EXPECT_FALSE(status.alarm_measurement);
}

}  // namespace
}  // namespace inspection_task_hub
