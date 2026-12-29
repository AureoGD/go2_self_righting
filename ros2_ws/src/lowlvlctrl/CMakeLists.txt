cmake_minimum_required(VERSION 3.8)
project(lowlvlctrl)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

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

add_library(lowlvlctrl_controller SHARED
  src/lowlvlctrl_controller.cpp
)

target_compile_features(lowlvlctrl_controller PUBLIC cxx_std_17)

target_include_directories(lowlvlctrl_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(lowlvlctrl_controller
  pinocchio::pinocchio
)

# Compile Pinocchio's algorithms here, with our optimisation flags. The library
# in /usr/local was built without them: the gravity torque took 0.3 ms.
target_compile_options(lowlvlctrl_controller PRIVATE
  -UPINOCCHIO_ENABLE_TEMPLATE_INSTANTIATION)

ament_target_dependencies(lowlvlctrl_controller
  controller_interface
  pluginlib
  rclcpp
  realtime_tools
  unitree_go
)

add_executable(measure_delay test/measure_delay.cpp)
target_compile_features(measure_delay PUBLIC cxx_std_17)
ament_target_dependencies(measure_delay rclcpp unitree_go)
install(TARGETS measure_delay DESTINATION lib/${PROJECT_NAME})

pluginlib_export_plugin_description_file(
  controller_interface
  lowlvlctrl_plugin.xml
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
  TARGETS lowlvlctrl_controller
  EXPORT export_lowlvlctrl_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)


install(
  PROGRAMS
    scripts/publish_sine_reference.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_export_targets(export_lowlvlctrl_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(controller_interface pluginlib rclcpp)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)
ament_package()