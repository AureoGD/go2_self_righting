cmake_minimum_required(VERSION 3.16)
project(self_righting_fsm CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(self_righting_core REQUIRED)

add_library(self_righting_fsm SHARED src/self_righting_fsm.cpp)
target_include_directories(self_righting_fsm PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(self_righting_fsm PUBLIC self_righting_core)

install(TARGETS self_righting_fsm EXPORT self_righting_fsmTargets LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

# For find_package(self_righting_fsm) in the other packages
install(EXPORT self_righting_fsmTargets DESTINATION share/self_righting_fsm/cmake)
install(FILES cmake/self_righting_fsmConfig.cmake DESTINATION share/self_righting_fsm/cmake)

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  set(CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../self_righting_core")
  add_executable(test_self_righting_fsm test/test_self_righting_fsm.cpp)
  target_include_directories(test_self_righting_fsm PRIVATE "${CORE_DIR}/test")
  target_link_libraries(test_self_righting_fsm self_righting_fsm GTest::gtest_main)
  target_compile_definitions(test_self_righting_fsm PRIVATE
    DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data"
    CORE_DATA_DIR="${CORE_DIR}/test/data"
    URDF_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../unitree_description/urdf/go2.urdf"
  )
  add_test(NAME test_self_righting_fsm COMMAND test_self_righting_fsm)
endif()
