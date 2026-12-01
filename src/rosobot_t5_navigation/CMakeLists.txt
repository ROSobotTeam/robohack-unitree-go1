cmake_minimum_required(VERSION 3.16)
project(rosobot_t5_navigation)

find_package(ament_cmake REQUIRED)
find_package(dwb_core REQUIRED)
find_package(dwb_critics REQUIRED)
find_package(dwb_plugins REQUIRED)
find_package(pluginlib REQUIRED)

add_library(reverse_heading_critic SHARED
  reverse_heading_critic.cpp rear_clearance_critic.cpp
  goal_center_critic.cpp stop_trajectory_generator.cpp)
target_compile_features(reverse_heading_critic PRIVATE cxx_std_17)
ament_target_dependencies(reverse_heading_critic dwb_core dwb_critics dwb_plugins pluginlib)

install(TARGETS reverse_heading_critic LIBRARY DESTINATION lib)
pluginlib_export_plugin_description_file(dwb_core critics.xml)
ament_package()
