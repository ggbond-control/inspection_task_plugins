#include <gtest/gtest.h>

#include "monitoring/sensor_properties.hpp"

namespace inspection_task_plugins {

TEST(SensorPropertiesTest, BuildsSensorArrayFromDiagnosticFields) {
  diagnostic_msgs::msg::DiagnosticStatus status;
  diagnostic_msgs::msg::KeyValue concentration;
  concentration.key = "sensor.1.concentration";
  concentration.value = "2.5";
  status.values.push_back(concentration);
  diagnostic_msgs::msg::KeyValue sensor_status;
  sensor_status.key = "sensor.1.status";
  sensor_status.value = "normal";
  status.values.push_back(sensor_status);

  EXPECT_EQ(gas_properties(status),
            "[{\"id\":\"1\",\"gas\":\"HF\",\"concentration\":2.5,"
            "\"unit\":\"ppm\",\"threshold\":1.0,\"high_alarm\":0,"
            "\"full_scale\":0,\"status\":\"normal\",\"temp\":0,\"humidity\":0}]");

}

TEST(SensorPropertiesTest, NormalizesLegacyInlineSensorPayload) {
  diagnostic_msgs::msg::DiagnosticStatus status;
  diagnostic_msgs::msg::KeyValue sensors;
  sensors.key = "sensors";
  sensors.value = "[{\"low_alarm\":1}]";
  status.values.push_back(sensors);

  EXPECT_EQ(gas_properties(status), "[{\"threshold\":1}]");
}

}  // namespace inspection_task_plugins
