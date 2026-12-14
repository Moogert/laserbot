cmake_minimum_required(VERSION 3.20)
project(bigboi_ros2_viz LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -O3 -march=sandybridge)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(OpenMP)

add_executable(bigboi_viz_node src/bigboi_viz_node.cpp)
target_include_directories(bigboi_viz_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../include)
ament_target_dependencies(bigboi_viz_node rclcpp sensor_msgs visualization_msgs geometry_msgs)
if(OpenMP_CXX_FOUND)
  target_link_libraries(bigboi_viz_node OpenMP::OpenMP_CXX)
endif()

install(TARGETS bigboi_viz_node DESTINATION lib/${PROJECT_NAME})
ament_package()
