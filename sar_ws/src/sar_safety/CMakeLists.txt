cmake_minimum_required(VERSION 3.8)
project(sar_safety)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)

install(PROGRAMS
  scripts/map_health_monitor.py
  scripts/system_health_dashboard.py
  scripts/run_config_snapshot.py
  scripts/comparison_runner.py
  scripts/aggregate_comparison.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()

