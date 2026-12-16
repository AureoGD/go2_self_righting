# lvlctrl

Joint PD with gravity compensation, at 500 Hz:

    torque = kp (q_ref - q) + kd (dq_ref - dq) + tau_ref + gravity

It reads `/lowstate` and the reference `/lvlctrl_ref`, and sends torques in `/lowcmd`.

## Delay

In `self_righting_sim`, the self-righting works if the torque is applied up to
3 ms after its measurement, and fails with 4 ms (`run_tests --delay 3`, with
the estimator and noise). To measure the part of `lvlctrl` on a computer, with
the robot and the simulator **off** and `lvlctrl` active:

    ros2 run lvlctrl measure_delay

The development workstation gives 1.4 ms, and 1.8 ms in the worst case. Most of
it is the wait for the next cycle, so `update_rate: 1000` in
`config/controllers.yaml` gives 0.6 and 0.9 ms. The network and the motors of
the robot add their own delay, which is not measured yet.
