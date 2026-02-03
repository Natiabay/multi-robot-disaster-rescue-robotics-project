cmake_minimum_required(VERSION 3.8)
project(sar_coordination)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)

# Install Python scripts
install(PROGRAMS
  scripts/mission_coordinator.py
  scripts/map_merger.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()



