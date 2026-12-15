cmake_minimum_required(VERSION 3.16)
project(self_righting_core CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

# Find the system Boost before Pinocchio does: the pip one (cmeel) listed in
# the CMAKE_PREFIX_PATH environment variable has no boost_system.
set(Boost_NO_BOOST_CMAKE ON)
set(CMAKE_FIND_USE_CMAKE_ENVIRONMENT_PATH OFF)
find_package(Boost REQUIRED COMPONENTS filesystem serialization system)
set(CMAKE_FIND_USE_CMAKE_ENVIRONMENT_PATH ON)
find_package(pinocchio REQUIRED)

# HPIPM and BLASFEO: see build_hpipm.sh at the root of the repository
set(HPIPM_PREFIX "${CMAKE_CURRENT_SOURCE_DIR}/../../../dependencies/install" CACHE PATH "HPIPM install folder")
if(NOT EXISTS "${HPIPM_PREFIX}/lib/libhpipm.a")
  message(FATAL_ERROR "HPIPM not found in ${HPIPM_PREFIX}: run build_hpipm.sh")
endif()

add_library(self_righting_core SHARED
  src/capture_point.cpp
  src/constraints.cpp
  src/gamma_builder.cpp
  src/mode.cpp
  src/modes/body_mode.cpp
  src/modes/go_safe.cpp
  src/modes/joint_mode.cpp
  src/modes/prepare.cpp
  src/modes/prone.cpp
  src/modes/roll.cpp
  src/modes/settle.cpp
  src/modes/stand_up.cpp
  src/modes/swing.cpp
  src/mpc_solver.cpp
  src/references.cpp
  src/robot_model.cpp
  src/scheduler.cpp
  src/swing_planner.cpp
)
target_include_directories(self_righting_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(self_righting_core SYSTEM PRIVATE
  ${HPIPM_PREFIX}/include ${HPIPM_PREFIX}/include/hpipm ${HPIPM_PREFIX}/include/blasfeo)
target_link_libraries(self_righting_core
  PUBLIC pinocchio::pinocchio
  PRIVATE ${HPIPM_PREFIX}/lib/libhpipm.a ${HPIPM_PREFIX}/lib/libblasfeo.a m)
target_compile_features(self_righting_core PUBLIC cxx_std_17)
# Compile Pinocchio's algorithms here, with our optimisation flags, instead of
# using the ones in libpinocchio_default.so. The one in /usr/local was built
# without optimisation: RobotModel::update() took 1.6 ms instead of some us.
target_compile_options(self_righting_core PRIVATE -UPINOCCHIO_ENABLE_TEMPLATE_INSTANTIATION)

install(TARGETS self_righting_core EXPORT self_righting_coreTargets LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

# For find_package(self_righting_core) in the other packages
install(EXPORT self_righting_coreTargets DESTINATION share/self_righting_core/cmake)
install(FILES cmake/self_righting_coreConfig.cmake DESTINATION share/self_righting_core/cmake)

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  foreach(test test_robot_model test_gamma_builder test_constraints test_references
      test_mpc_solver test_mode test_modes_match_python
      test_scheduler)
    add_executable(${test} test/${test}.cpp)
    target_link_libraries(${test} self_righting_core GTest::gtest_main)
    target_compile_definitions(${test} PRIVATE
      DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data"
      URDF_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../unitree_description/urdf/go2.urdf"
    )
    add_test(NAME ${test} COMMAND ${test})
  endforeach()
endif()
