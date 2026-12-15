# go2_state_estimator

Gives the `RobotState` that the self-righting controller needs, from what the
Go2 measures: IMU and joints (`SensorData`). Plain C++ library, no ROS. The
floor must be flat and horizontal.

```cpp
StateEstimator estimator(urdf_path);
const RobotState & state = estimator.update(sensors, 0.002);  // every new measurement
```

| Quantity | How |
|---|---|
| orientation, angular velocity | IMU. The sign of the quaternion is kept continuous. |
| height | the lowest point of the robot is on the floor (shapes in `robot_shape.cpp`) |
| velocity | integral of the accelerometer, corrected with the points on the floor, which do not move. Points that slide have less weight. |
| foot contact | force on the foot, from the measured torque minus the torque of the same motion without contact. The foot must also be near the floor. |
| horizontal position | integral of the velocity. It drifts, and the controller does not use it. |

The constants are at the top of `state_estimator.cpp`. The noise in
`self_righting_sim` with which they were chosen is a guess: measure it on the
robot and choose them again.
