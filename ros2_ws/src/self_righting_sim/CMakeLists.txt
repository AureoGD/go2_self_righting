cmake_minimum_required(VERSION 3.16)
project(self_righting_sim CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

set(MUJOCO_DIR "$ENV{HOME}/.mujoco/mujoco-4.1.0" CACHE PATH "MuJoCo, with include/ and lib/")

# The robot computer has no MuJoCo and does not need this package
find_library(MUJOCO_LIBRARY mujoco PATHS "${MUJOCO_DIR}/lib" NO_DEFAULT_PATH)
if(NOT MUJOCO_LIBRARY)
  message(WARNING "MuJoCo not found in ${MUJOCO_DIR}: self_righting_sim will not be built")
  install(FILES package.xml DESTINATION share/self_righting_sim)
  return()
endif()

find_package(go2_state_estimator REQUIRED)
find_package(self_righting_fsm REQUIRED)
find_package(Threads REQUIRED)

add_executable(run_tests src/run_tests.cpp src/go2_sim.cpp)
target_include_directories(run_tests PRIVATE "${MUJOCO_DIR}/include")
target_link_libraries(run_tests go2_state_estimator self_righting_fsm "${MUJOCO_LIBRARY}" Threads::Threads)
target_compile_definitions(run_tests PRIVATE
  SCENE_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../../../reference/python_rgc_mpc/sim/assets/unitree_go2/scene.xml"
  URDF_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../unitree_description/urdf/go2.urdf"
  POSES_FILE="${CMAKE_CURRENT_SOURCE_DIR}/data/start_poses.txt"
)
install(TARGETS run_tests DESTINATION lib/self_righting_sim)

# Unitree's own model of the robot (stiff feet, friction 0.4), starting upside
# down on a flat floor. The ROS simulation uses it too.
set(UNITREE_GO2 "${CMAKE_CURRENT_SOURCE_DIR}/../../../dependencies/unitree_mujoco/unitree_robots/go2")
set(FALLEN_SCENE "${CMAKE_CURRENT_BINARY_DIR}/go2_fallen.xml")
if(EXISTS "${UNITREE_GO2}/go2.xml")
  file(READ "${UNITREE_GO2}/go2.xml" model)
  string(REPLACE "meshdir=\"assets\"" "meshdir=\"${UNITREE_GO2}/assets\"" model "${model}")
  string(REPLACE "<body name=\"base_link\" pos=\"0 0 0.445\""
    "<light pos=\"0 0 3\" directional=\"true\"/>
    <geom name=\"floor\" size=\"0 0 0.05\" type=\"plane\" rgba=\"0.3 0.4 0.5 1\"/>
    <body name=\"base_link\" pos=\"0 0 0.3\" quat=\"0 1 0 0\"" model "${model}")
  file(WRITE "${FALLEN_SCENE}" "${model}")
  install(FILES "${FALLEN_SCENE}" DESTINATION share/self_righting_sim)
endif()

include(CTest)
if(BUILD_TESTING)
  add_test(NAME stands_up COMMAND run_tests --poses 12)
  add_test(NAME stands_up_low_friction COMMAND run_tests --poses 12 --friction 0.4)
  add_test(NAME stands_up_with_estimator COMMAND run_tests --poses 12 --friction 0.6 --estimator 1 --noise 1)
  add_test(NAME stands_up_with_robot_timing COMMAND run_tests --poses 12 --friction 0.6 --estimator 1 --noise 1 --delay 3)
  if(EXISTS "${FALLEN_SCENE}")
    add_test(NAME stands_up_unitree_model COMMAND
      run_tests --poses 12 --scene "${FALLEN_SCENE}" --estimator 1 --noise 1 --delay 3)
  endif()
endif()
