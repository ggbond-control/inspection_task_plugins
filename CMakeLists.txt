cmake_minimum_required(VERSION 3.8)
project(inspection_task_plugins)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(inspection_task_hub REQUIRED)
find_package(inspection_sensor_sdk REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(inspection_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(jsoncpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(CURL REQUIRED)

add_library(inspection_task_plugins SHARED
  src/traffic/traffic_control.cpp
  src/executors/service_topic_plugin.cpp
  src/executors/trigger_task_plugin.cpp
  src/executors/motion_command_plugin.cpp
  src/executors/gimbal_task_plugin.cpp
  src/executors/obstacle_snapshot.cpp
  src/executors/light_controller.cpp
  src/monitoring/diagnostic_sensor_plugin.cpp
  src/monitoring/generic_sensor_plugin.cpp
  src/monitoring/sensor_properties.cpp
  src/monitoring/sensor_properties_plugin.cpp
  src/executors/media_tasks_plugin.cpp
  src/executors/live_stream_policy_plugin.cpp
  src/executors/capture_task_executor.cpp
  src/executors/algorithm_task_executor.cpp
  src/executors/algorithm_result_media_manager.cpp
  src/config/capture_task_config.cpp
  src/config/algorithm_task_config.cpp
  src/config/alarm_task_config.cpp
  src/config/gimbal_task_config.cpp
  src/config/device_calibration.cpp
  src/config/motion_task_config.cpp
  src/config/trigger_alarm_config.cpp
  src/monitoring/health_plugins.cpp
  src/monitoring/sensor_monitor_plugin.cpp
  src/monitoring/gas_monitor.cpp
  src/monitoring/thermal_camera_monitor.cpp
  src/monitoring/thermal_camera_status.cpp
  src/monitoring/thermal_camera_properties.cpp
  src/platform/platform_sinks.cpp
  src/platform/energy_usage_recorder.cpp
  src/platform/inspection_report_manager.cpp
  src/platform/platform_action_event_publisher.cpp
  src/platform/platform_event_adapter.cpp
)
target_include_directories(inspection_task_plugins PRIVATE include)
ament_target_dependencies(inspection_task_plugins pluginlib rclcpp rclcpp_action rcl_interfaces std_msgs std_srvs diagnostic_msgs inspection_interfaces geometry_msgs nav_msgs control_msgs ament_index_cpp)
target_link_libraries(inspection_task_plugins
  inspection_task_hub::task_hub_plugin_api
  inspection_sensor_sdk::inspection_sensor_sdk
  nlohmann_json::nlohmann_json
  JsonCpp::JsonCpp
  CURL::libcurl
)
pluginlib_export_plugin_description_file(inspection_task_hub plugins.xml)
install(TARGETS inspection_task_plugins LIBRARY DESTINATION lib)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)

install(PROGRAMS scripts/fetch_inspection_reports.py scripts/validate_sensor_contract.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/inspection_report.css scripts/requirements-pdf.txt DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(nav2_msgs REQUIRED)
  ament_add_gtest(traffic_gate_test test/unit/traffic_gate_test.cpp)
  target_include_directories(traffic_gate_test PRIVATE include)
  target_link_libraries(traffic_gate_test inspection_task_hub::task_hub_plugin_api)
  ament_add_gtest(async_task_service_test test/unit/async_task_service_test.cpp
    ENV ROS_DOMAIN_ID=190 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
        RMW_IMPLEMENTATION=rmw_fastrtps_cpp)
  target_include_directories(async_task_service_test PRIVATE include)
  ament_target_dependencies(async_task_service_test pluginlib rclcpp rclcpp_action rcl_interfaces
    std_srvs nav2_msgs inspection_interfaces)
  target_link_libraries(async_task_service_test inspection_task_plugins inspection_task_hub::task_hub_core)
  ament_add_gtest(localization_loss_test test/unit/localization_loss_test.cpp)
  target_include_directories(localization_loss_test PRIVATE include)
  ament_target_dependencies(localization_loss_test diagnostic_msgs)
  ament_add_gtest(gimbal_pose_resolver_test test/unit/gimbal_pose_resolver_test.cpp)
  target_include_directories(gimbal_pose_resolver_test PRIVATE include)
  ament_target_dependencies(gimbal_pose_resolver_test nav_msgs)
  target_link_libraries(gimbal_pose_resolver_test inspection_task_hub::task_hub_plugin_api)
  ament_add_gtest(sensor_properties_test test/unit/sensor_properties_test.cpp src/monitoring/sensor_properties.cpp)
  target_include_directories(sensor_properties_test PRIVATE include)
  ament_target_dependencies(sensor_properties_test diagnostic_msgs)
  ament_add_gtest(thermal_camera_status_test test/unit/thermal_camera_status_test.cpp)
  target_include_directories(thermal_camera_status_test PRIVATE include)
  target_link_libraries(thermal_camera_status_test inspection_task_plugins inspection_task_hub::task_hub_plugin_api)
  ament_target_dependencies(thermal_camera_status_test rclcpp diagnostic_msgs)
  ament_add_gtest(monitor_stop_test test/unit/monitor_stop_test.cpp
    ENV ROS_DOMAIN_ID=189 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
        RMW_IMPLEMENTATION=rmw_fastrtps_cpp)
  target_include_directories(monitor_stop_test PRIVATE include)
  target_link_libraries(monitor_stop_test inspection_task_plugins)
  ament_target_dependencies(monitor_stop_test rclcpp rcl_interfaces diagnostic_msgs std_srvs)
  ament_add_gtest(generic_sensor_plugin_test test/unit/generic_sensor_plugin_test.cpp
    ENV ROS_DOMAIN_ID=188 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
        RMW_IMPLEMENTATION=rmw_fastrtps_cpp)
  target_include_directories(generic_sensor_plugin_test PRIVATE include)
  target_link_libraries(generic_sensor_plugin_test inspection_task_plugins inspection_task_hub::task_hub_core inspection_sensor_sdk::inspection_sensor_sdk)
  ament_target_dependencies(generic_sensor_plugin_test pluginlib rclcpp rcl_interfaces std_msgs std_srvs diagnostic_msgs)
  foreach(sensor_test IN ITEMS atmospheric_monitor_test ultrahigh_monitor_test alarm_rearm_smoke_test smoke_alarm_metadata_test)
    add_executable(${sensor_test} test/unit/${sensor_test}.cpp)
    target_include_directories(${sensor_test} PRIVATE include)
    target_link_libraries(${sensor_test} inspection_task_plugins inspection_task_hub::task_hub_alarm_policy)
  endforeach()
  add_test(NAME alarm_rearm_smoke_test COMMAND alarm_rearm_smoke_test)
  set_tests_properties(alarm_rearm_smoke_test PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
  add_test(NAME atmospheric_monitor_test COMMAND atmospheric_monitor_test)
  add_test(NAME smoke_monitor_audio_test COMMAND atmospheric_monitor_test smoke)
  add_test(NAME ultrahigh_monitor_test COMMAND ultrahigh_monitor_test)
  add_test(NAME smoke_alarm_metadata_test COMMAND smoke_alarm_metadata_test)
  set_tests_properties(atmospheric_monitor_test smoke_monitor_audio_test ultrahigh_monitor_test
    smoke_alarm_metadata_test PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE)
  set_tests_properties(atmospheric_monitor_test smoke_monitor_audio_test PROPERTIES
    ENVIRONMENT "ROS_DOMAIN_ID=176;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
  set_tests_properties(ultrahigh_monitor_test PROPERTIES
    ENVIRONMENT "ROS_DOMAIN_ID=177;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  enable_testing()
  ament_add_gtest(inspection_report_manager_test test/unit/inspection_report_manager_test.cpp)
  target_include_directories(inspection_report_manager_test PRIVATE include)
  target_link_libraries(inspection_report_manager_test inspection_task_plugins
    inspection_task_hub::task_hub_plugin_api JsonCpp::JsonCpp)
  add_executable(energy_usage_recorder_test test/unit/energy_usage_recorder_test.cpp)
  target_include_directories(energy_usage_recorder_test PRIVATE include)
  target_link_libraries(energy_usage_recorder_test inspection_task_plugins inspection_task_hub::task_hub_plugin_api)
  add_test(NAME energy_usage_recorder_test COMMAND energy_usage_recorder_test)
  add_test(NAME fetch_inspection_reports_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/unit/fetch_inspection_reports_test.py)
  set_tests_properties(fetch_inspection_reports_test PROPERTIES TIMEOUT 30)
  add_test(NAME fetch_inspection_reports_pdf_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/unit/fetch_inspection_reports_pdf_test.py)
  set_tests_properties(fetch_inspection_reports_pdf_test PROPERTIES TIMEOUT 60)
  get_filename_component(task_hub_prefix "${inspection_task_hub_DIR}/../../.." ABSOLUTE)
  foreach(task_test IN ITEMS set_mode_task_test set_speed_limit_task_test set_gait_task_test
      manual_focus_calibration_test device_calibration_test platform_event_adapter_test)
    ament_add_gtest(${task_test} test/unit/${task_test}.cpp)
    target_include_directories(${task_test} PRIVATE include)
    target_link_libraries(${task_test} inspection_task_plugins inspection_task_hub::task_hub_core)
  endforeach()
  target_compile_definitions(manual_focus_calibration_test PRIVATE
    CALIBRATION_SOURCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/manual_focus_calibration.yaml")
  foreach(config_test IN ITEMS route_manager_multi_waypoint_defaults_test trigger_alarm_task_test)
    add_executable(${config_test} test/unit/${config_test}.cpp)
    target_include_directories(${config_test} PRIVATE include)
    target_link_libraries(${config_test} inspection_task_plugins inspection_task_hub::task_hub_core)
    add_test(NAME ${config_test} COMMAND ${config_test})
  endforeach()
  ament_add_gtest(capture_task_config_test test/unit/capture_task_config_test.cpp)
  target_include_directories(capture_task_config_test PRIVATE include)
  target_link_libraries(capture_task_config_test inspection_task_plugins inspection_task_hub::task_hub_core)
  ament_add_gtest(thermal_alarm_config_test test/unit/thermal_alarm_config_test.cpp)
  target_include_directories(thermal_alarm_config_test PRIVATE include)
  target_link_libraries(thermal_alarm_config_test inspection_task_plugins inspection_task_hub::task_hub_core)
  target_compile_definitions(thermal_alarm_config_test PRIVATE
    THERMAL_EXAMPLE_ROUTE="${task_hub_prefix}/share/inspection_task_hub/config/selected_region_thermal_example.yaml")
  add_executable(call_num_algo_task_test test/unit/call_num_algo_task_test.cpp)
  target_include_directories(call_num_algo_task_test PRIVATE include)
  target_link_libraries(call_num_algo_task_test inspection_task_plugins inspection_task_hub::task_hub_core)
  add_test(NAME call_num_algo_task_test COMMAND call_num_algo_task_test)
  set(task_hub_node "${task_hub_prefix}/lib/inspection_task_hub/task_hub_node")
  add_test(NAME traffic_gate_chain_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/chain/traffic_gate_chain_test.py "${task_hub_node}")
  set_tests_properties(traffic_gate_chain_test PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
  add_test(NAME device_calibration_chain_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/chain/device_calibration_chain_test.py "${task_hub_node}")
  set_tests_properties(device_calibration_chain_test PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
  add_test(NAME platform_sink_chain_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/chain/platform_sink_chain_test.py "${task_hub_node}")
  set_tests_properties(platform_sink_chain_test PROPERTIES TIMEOUT 90 RUN_SERIAL TRUE)
  ament_add_gtest(algorithm_result_media_manager_test test/unit/algorithm_result_media_manager_test.cpp)
  target_include_directories(algorithm_result_media_manager_test PRIVATE include)
  target_link_libraries(algorithm_result_media_manager_test inspection_task_plugins)
  add_test(NAME thermal_alarm_reporting_chain_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/chain/thermal_alarm_reporting_chain_test.py "${task_hub_node}")
  set_tests_properties(thermal_alarm_reporting_chain_test PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
  add_test(NAME single_detection_chain_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/chain/single_detection_chain_test.py "${task_hub_node}")
  set_tests_properties(single_detection_chain_test PROPERTIES TIMEOUT 150 RUN_SERIAL TRUE)
  add_test(NAME visual_algorithm_alarm_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/chain/visual_algorithm_alarm_test.py "${task_hub_node}")
  set_tests_properties(visual_algorithm_alarm_test PROPERTIES TIMEOUT 65 RUN_SERIAL TRUE)
  add_test(NAME task_plugin_chain_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/chain/task_plugin_chain_test.py)
  set_tests_properties(task_plugin_chain_test PROPERTIES TIMEOUT 60)
  add_test(NAME mode_action_chain_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/chain/mode_action_chain_test.py
      "${task_hub_node}")
  set_tests_properties(mode_action_chain_test PROPERTIES TIMEOUT 90 RUN_SERIAL TRUE)
  add_test(NAME set_speed_limit_chain_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/chain/set_speed_limit_chain_test.py
      "${task_hub_node}")
  set_tests_properties(set_speed_limit_chain_test PROPERTIES TIMEOUT 65 RUN_SERIAL TRUE)
  add_test(NAME gimbal_camera_settings_chain_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/chain/gimbal_camera_settings_chain_test.py
      "${task_hub_node}")
  set_tests_properties(gimbal_camera_settings_chain_test PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE)
  add_test(NAME live_stream_policy_chain_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/chain/live_stream_policy_chain_test.py
      "${task_hub_node}")
  set_tests_properties(live_stream_policy_chain_test PROPERTIES TIMEOUT 65 RUN_SERIAL TRUE)
  add_test(NAME gimbal_horizon_chain_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/chain/gimbal_horizon_chain_test.py
      "${task_hub_node}")
  set_tests_properties(gimbal_horizon_chain_test PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
  install(TARGETS alarm_rearm_smoke_test atmospheric_monitor_test ultrahigh_monitor_test
    smoke_alarm_metadata_test call_num_algo_task_test DESTINATION lib/${PROJECT_NAME})
endif()

ament_package()
