cmake_minimum_required(VERSION 3.16)
project(self_righting_controller)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(go2_state_estimator REQUIRED)
find_package(rclcpp REQUIRED)
find_package(self_righting_fsm REQUIRED)
find_package(std_srvs REQUIRED)
find_package(unitree_go REQUIRED)

add_executable(self_righting_controller src/self_righting_controller.cpp)
target_compile_features(self_righting_controller PUBLIC cxx_std_17)
target_link_libraries(self_righting_controller go2_state_estimator self_righting_fsm)
ament_target_dependencies(self_righting_controller rclcpp std_srvs unitree_go)

install(TARGETS self_righting_controller DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
