cmake_minimum_required(VERSION 3.8)
project(oop)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters segmentation features)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(CSF REQUIRED)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${CSF_INCLUDE_DIRS}
)

add_executable(ground_segmentation_node
  src/main.cpp
  src/ground_segmentation_node.cpp
  src/stages/convert_stage.cpp
  src/stages/csf_stage.cpp
  src/stages/normal_stage.cpp
  src/stages/passthrough_stage.cpp
  src/stages/outlier_stage.cpp
  src/stages/ransac_stage.cpp
  src/stages/merge_stage.cpp
)
ament_export_dependencies(rclcpp sensor_msgs pcl_conversions)
ament_target_dependencies(ground_segmentation_node
  rclcpp
  sensor_msgs
  pcl_conversions
)
target_link_libraries(ground_segmentation_node
  ${PCL_LIBRARIES}
  CSF
)
target_link_libraries(ground_segmentation_node
  ${PCL_LIBRARIES}
)

install(TARGETS ground_segmentation_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
