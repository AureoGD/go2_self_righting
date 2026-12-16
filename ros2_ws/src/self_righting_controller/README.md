# self_righting_controller

ROS 2 node of the self-righting: estimator, FSM and MPC together.

    /lowstate -> estimator (every message) -> FSM and MPC (100 Hz) -> /lvlctrl_ref -> lvlctrl

It uses nothing from the simulator that the real robot does not have.

## Simulation

```bash
cd ~/unitree_sim && source setup_ros2.sh
ros2 launch self_righting_controller simulation.launch.py   # robot upside down
# In another terminal, also with setup_ros2.sh:
ros2 service call /self_righting_controller/start std_srvs/srv/Trigger
ros2 service call /self_righting_controller/stop std_srvs/srv/Trigger
```

Before `start` and after `stop` the robot holds its joint position. If
`/lowstate` stops, the node sends no references, `lvlctrl` sends zero torque after its
timeout, and later the robot holds the position where it is.

`stop` is not an emergency stop: the motors stay on.

## Not ready for the real robot

There are no limits of time, temperature or posture, and a failed MPC only
gives a warning (its joint reference does not change in that step).
