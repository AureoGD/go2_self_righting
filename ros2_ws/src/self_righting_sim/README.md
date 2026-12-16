# self_righting_sim

Tests the C++ self-righting controller in MuJoCo, without ROS and with the exact
state of the simulator or with the one of `go2_state_estimator`. It starts from the same 240 fallen poses as the Python
`run_tests.py`.

```bash
cd ~/unitree_sim && source setup_ros2.sh && cd ros2_ws
colcon build --packages-up-to self_righting_sim
build/self_righting_sim/run_tests                          # 40 poses
build/self_righting_sim/run_tests --poses 240 --friction 0.6
build/self_righting_sim/run_tests --pose 154               # one pose, prints the modes
build/self_righting_sim/run_tests --estimator 1 --noise 1  # estimated state, noisy sensors
build/self_righting_sim/run_tests --estimator 1 --noise 1 --delay 3  # and the PD of the robot: 500 Hz, 3 ms late
```

It always prints the errors of the estimator in each mode. The noise levels are
in `go2_sim.cpp`; they are guesses until we measure the robot.

It uses MuJoCo 4.1.0. Python uses 3.17.0; for an identical comparison give
another folder with `--cmake-args -DMUJOCO_DIR=...`.
