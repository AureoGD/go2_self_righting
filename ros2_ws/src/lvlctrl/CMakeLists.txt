cmake_minimum_required(VERSION 3.8)
project(lvlctrl)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

# Find the system Boost before Pinocchio does: the pip one (cmeel) listed in
# the CMAKE_PREFIX_PATH environment variable has no boost_system.
set(Boost_NO_BOOST_CMAKE ON)
set(CMAKE_FIND_USE_CMAKE_ENVIRONMENT_PATH OFF)
find_package(Boost REQUIRED COMPONENTS filesystem serialization system)
set(CMAKE_FIND_USE_CMAKE_ENVIRONMENT_PATH ON)

find_package(pinocchio REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(unitree_go REQUIRED)

add_library(lvlctrl_controller SHARED
  src/lvlctrl_controller.cpp
)

target_compile_features(lvlctrl_controller PUBLIC cxx_std_17)

target_include_directories(lvlctrl_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(lvlctrl_controller
  pinocchio::pinocchio
)

ament_target_dependencies(lvlctrl_controller
  controller_interface
  pluginlib
  rclcpp
  realtime_tools
  unitree_go
)

pluginlib_export_plugin_description_file(
  controller_interface
  lvlctrl_plugin.xml
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(
  TARGETS lvlctrl_controller
  EXPORT export_lvlctrl_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)


install(
  PROGRAMS
    scripts/publish_sine_reference.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_export_targets(export_lvlctrl_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(controller_interface pluginlib rclcpp)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)
ament_package()