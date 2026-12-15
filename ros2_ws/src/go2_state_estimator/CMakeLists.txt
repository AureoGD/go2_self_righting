cmake_minimum_required(VERSION 3.16)
project(go2_state_estimator CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(self_righting_core REQUIRED)

add_library(go2_state_estimator SHARED src/robot_shape.cpp src/state_estimator.cpp)
target_include_directories(go2_state_estimator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(go2_state_estimator PUBLIC self_righting_core)
# Same as in self_righting_core: use Pinocchio compiled with our flags
target_compile_options(go2_state_estimator PRIVATE -UPINOCCHIO_ENABLE_TEMPLATE_INSTANTIATION)

install(TARGETS go2_state_estimator EXPORT go2_state_estimatorTargets LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

# For find_package(go2_state_estimator) in the other packages
install(EXPORT go2_state_estimatorTargets DESTINATION share/go2_state_estimator/cmake)
install(FILES cmake/go2_state_estimatorConfig.cmake DESTINATION share/go2_state_estimator/cmake)

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(test_state_estimator test/test_state_estimator.cpp)
  target_link_libraries(test_state_estimator go2_state_estimator GTest::gtest_main)
  target_compile_definitions(test_state_estimator PRIVATE
    URDF_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../unitree_description/urdf/go2.urdf"
  )
  add_test(NAME test_state_estimator COMMAND test_state_estimator)
endif()
