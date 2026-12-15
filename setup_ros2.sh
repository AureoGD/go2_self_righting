source /opt/ros/humble/setup.bash

source ~/unitree_sim/dependencies/unitree_ros2/cyclonedds_ws/install/setup.bash

source ~/unitree_sim/ros2_ws/install/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=1

export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo" /></Interfaces></General></Domain></CycloneDDS>'