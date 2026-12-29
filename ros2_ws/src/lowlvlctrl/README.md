# lowlvlctrl

Joint PD with gravity compensation, at 500 Hz:

    torque = kp (q_ref - q) + kd (dq_ref - dq) + tau_ref + gravity

It reads `/lowstate` and the reference `/lowlvlctrl_ref`, and sends torques in `/lowcmd`.

## Delay

In `self_righting_sim`, the self-righting works if the torque is applied up to
3 ms after its measurement, and fails with 4 ms (`run_tests --delay 3`, with
the estimator and noise). To measure the part of `lowlvlctrl` on a computer, with
the robot and the simulator **off** and `lowlvlctrl` active:

    ros2 run lowlvlctrl measure_delay

Most of the delay is the wait for the next cycle, so it changes every time the
programs start: the development workstation gives medians from 0.2 to 1.4 ms,
and 2.4 ms in the worst case. `update_rate: 1000` in `config/controllers.yaml`
halves this wait. The network and the motors of
the robot add their own delay, which is not measured yet.
