#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from unitree_go.msg import LowState, LowCmd


# Standing pose (hip, thigh, calf), the same for the four legs
STAND_POSE = [0.0, 0.9, -1.8] * 4


def smooth_step(t, duration):
    """Go smoothly from 0 to 1 in `duration` seconds. Returns value and rate."""
    if t <= 0.0:
        return 0.0, 0.0
    if t >= duration:
        return 1.0, 0.0
    w = math.pi / duration
    return 0.5 * (1.0 - math.cos(w * t)), 0.5 * w * math.sin(w * t)


class SineReferencePublisher(Node):

    def __init__(self):
        super().__init__("sine_reference_publisher")

        # Signal parameters
        self.frequency = 0.1       # Hz
        self.amplitude = 0.1      # rad
        self.kp = 100.0
        self.kd = 3.0
        self.stand_time = 3.0     # s, initial pose -> standing pose
        self.fade_time = 2.0      # s, sine amplitude 0 -> full
        self.publish_rate = 50.0   # Hz

        self.q0 = None
        self.start_time = None

        self.subscription = self.create_subscription(
            LowState,
            "/lowstate",
            self.lowstate_callback,
            10
        )

        self.publisher = self.create_publisher(
            LowCmd,
            "/lowlvlctrl_ref",
            10
        )

        self.timer = self.create_timer(
            1.0 / self.publish_rate,
            self.publish_reference
        )

        self.get_logger().info("Waiting for /lowstate...")

    def lowstate_callback(self, msg):

        if self.q0 is not None:
            return

        self.q0 = [
            float(msg.motor_state[i].q)
            for i in range(12)
        ]

        self.start_time = self.get_clock().now()

        self.get_logger().info(
            f"Initial positions: {self.q0}"
        )

    def publish_reference(self):

        if self.q0 is None:
            return

        elapsed = (
            self.get_clock().now() - self.start_time
        ).nanoseconds * 1e-9

        omega = 2.0 * math.pi * self.frequency

        stand, stand_rate = smooth_step(elapsed, self.stand_time)
        fade, fade_rate = smooth_step(
            elapsed - self.stand_time, self.fade_time)

        msg = LowCmd()

        for i in range(12):

            phase = i * math.pi / 6.0

            q_ref = (
                self.q0[i]
                + stand * (STAND_POSE[i] - self.q0[i])
                + fade * self.amplitude * math.sin(omega * elapsed + phase)
            )

            dq_ref = (
                stand_rate * (STAND_POSE[i] - self.q0[i])
                + fade_rate * self.amplitude
                * math.sin(omega * elapsed + phase)
                + fade * self.amplitude * omega
                * math.cos(omega * elapsed + phase)
            )

            motor = msg.motor_cmd[i]

            motor.q = q_ref
            motor.dq = dq_ref
            motor.tau = 0.0
            motor.kp = self.kp
            motor.kd = self.kd

        self.publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)
    node = SineReferencePublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
