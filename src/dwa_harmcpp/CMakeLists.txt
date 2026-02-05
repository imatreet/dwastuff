cmake_minimum_required(VERSION 3.8)
project(dwa_harmcpp)


if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)


find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)


find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)



include_directories(
  ${PCL_INCLUDE_DIRS}
)

add_executable(points_filter_node
  src/points.cpp
)

ament_target_dependencies(points_filter_node
  rclcpp
  sensor_msgs
  tf2
  tf2_ros
  tf2_sensor_msgs
  pcl_conversions

)

target_link_libraries(points_filter_node
  ${PCL_LIBRARIES}
)

install(
  TARGETS points_filter_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch urdf world
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

