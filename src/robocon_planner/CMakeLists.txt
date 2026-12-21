cmake_minimum_required(VERSION 3.8)
project(robocon_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(yastar STATIC
  src/yastar.cpp
)
target_compile_features(yastar PUBLIC cxx_std_20)
target_include_directories(yastar PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(yastar PUBLIC Eigen3::Eigen)

add_executable(global_planner_node
  src/global_planner_node.cpp
)
target_compile_features(global_planner_node PUBLIC cxx_std_20)
target_link_libraries(global_planner_node yastar)
ament_target_dependencies(global_planner_node
  rclcpp
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
)

add_executable(path_follower_node
  src/path_follower_node.cpp
)
target_compile_features(path_follower_node PUBLIC cxx_std_20)
ament_target_dependencies(path_follower_node
  rclcpp
  std_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
)

add_executable(mission_manager_node
  src/mission_manager_node.cpp
)
target_compile_features(mission_manager_node PUBLIC cxx_std_20)
target_link_libraries(mission_manager_node yaml-cpp)
ament_target_dependencies(mission_manager_node
  rclcpp
  std_msgs
  std_srvs
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_ros
)

install(TARGETS yastar global_planner_node path_follower_node mission_manager_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
