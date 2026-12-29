# self_righting_controller

ros2_control controller of the self-righting: estimator, FSM and MPC together.

    /lowstate -> estimator (500 Hz) -> FSM and MPC (100 Hz) -> /lowlvlctrl_ref -> lowlvlctrl

It runs in the same controller manager as `lowlvlctrl`. `update()` runs only the
estimator: the MPC takes up to 6 ms, so it has its own thread and does not delay
`lowlvlctrl`. Like `lowlvlctrl`, it uses the topics of the robot and no ros2_control
interfaces.

It uses nothing from the simulator that the real robot does not have.

## Simulation

```bash
cd ~/unitree_sim && source setup_ros2.sh
ros2 launch self_righting_controller simulation.launch.py   # robot upside down
# In another terminal, also with setup_ros2.sh:
ros2 service call /self_righting_controller/start std_srvs/srv/Trigger
ros2 service call /self_righting_controller/stop std_srvs/srv/Trigger
```

Before `start` and after `stop` the robot holds its joint position. If the
controller is deactivated, `lowlvlctrl` sends zero torque after its timeout:

```bash
ros2 control switch_controllers --deactivate self_righting_controller
ros2 control switch_controllers --activate self_righting_controller   # holds, waits for start
```

If `/lowstate` stops, the controller sends no references, `lowlvlctrl` sends zero torque after its
timeout, and later the robot holds the position where it is.

`stop` is not an emergency stop: the motors stay on.

## Not ready for the real robot

There are no limits of time, temperature or posture, and a failed MPC only
gives a warning (its joint reference does not change in that step).
