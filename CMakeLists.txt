cmake_minimum_required(VERSION 3.8)
project(inspection_task_plugins)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(inspection_task_hub REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)

add_library(inspection_task_plugins SHARED
  src/service_topic_plugin.cpp
  src/diagnostic_sensor_plugin.cpp
)
ament_target_dependencies(inspection_task_plugins pluginlib rclcpp std_msgs std_srvs diagnostic_msgs)
target_link_libraries(inspection_task_plugins
  inspection_task_hub::task_hub_plugin_api
  nlohmann_json::nlohmann_json
)
pluginlib_export_plugin_description_file(inspection_task_hub plugins.xml)
install(TARGETS inspection_task_plugins LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  enable_testing()
  add_test(NAME task_plugin_chain_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/task_plugin_chain_test.py)
  set_tests_properties(task_plugin_chain_test PROPERTIES TIMEOUT 60)
endif()

ament_package()
