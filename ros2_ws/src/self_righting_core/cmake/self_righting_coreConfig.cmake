# Same Boost workaround as in CMakeLists.txt of this package.
set(Boost_NO_BOOST_CMAKE ON)
set(CMAKE_FIND_USE_CMAKE_ENVIRONMENT_PATH OFF)
find_package(Boost REQUIRED COMPONENTS filesystem serialization system)
set(CMAKE_FIND_USE_CMAKE_ENVIRONMENT_PATH ON)
find_package(pinocchio REQUIRED)

include("${CMAKE_CURRENT_LIST_DIR}/self_righting_coreTargets.cmake")
