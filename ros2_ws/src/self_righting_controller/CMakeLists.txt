cmake_minimum_required(VERSION 3.16)
project(self_righting_controller)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(go2_state_estimator REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(self_righting_fsm REQUIRED)
find_package(std_srvs REQUIRED)
find_package(unitree_go REQUIRED)

add_library(self_righting_controller SHARED src/self_righting_controller.cpp)
target_compile_features(self_righting_controller PUBLIC cxx_std_17)
target_link_libraries(self_righting_controller go2_state_estimator self_righting_fsm)
ament_target_dependencies(self_righting_controller
  controller_interface pluginlib rclcpp realtime_tools std_srvs unitree_go)
pluginlib_export_plugin_description_file(
  controller_interface self_righting_controller_plugin.xml)

install(TARGETS self_righting_controller DESTINATION lib)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()
