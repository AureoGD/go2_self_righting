"""Write the data that tests RobotModel in self_righting_core.

    ~/mujoco_sr/.venv/bin/python export_robot_model.py

Records states along one CW and one CCW self-righting, and the quantities
PinocchioEngine computes for them.
"""
import copy

import mujoco
import numpy as np
import pinocchio as pin

from control.self_righting.rgc_mpc_cpp import SchedulerRGCMPCHpipm
from fsm.self_righting_fsm import RobotStatus, SelfRightingFSM
from sim.engine.pinocchio_engine import PinocchioEngine
from sim.go2_sim import Go2Sim

ASSETS = "sim/assets/unitree_go2/"
OUTPUT = "../../ros2_ws/src/self_righting_core/test/data/robot_model.txt"
LEGS = ["FR", "FL", "RR", "RL"]
PARTS = ["hip", "thigh", "calf", "foot"]


def record(engine, side, every=20):
    model = mujoco.MjModel.from_xml_path(ASSETS + "scene.xml")
    sim = Go2Sim(model, mujoco.MjData(model), SchedulerRGCMPCHpipm(pin_engine=engine), engine)
    sim.debug_viz = None
    sim.reset_robot_pose(b0=[0, 0, 0.3], r0=[np.pi, 0, 0.3], q0=[0.7, 1.4, -2.6, -0.7, 1.4, -2.6] * 2)
    fsm = SelfRightingFSM(side)
    status = RobotStatus(sim.state, sim.controller.task_state, sim.torque_limits, sim.joint_limits)

    states = []
    for tick in range(1200):
        sim.simulation_loop(0 if tick < 100 else fsm.update(status))
        if tick % every == 0:
            states.append(copy.deepcopy(sim.rs))
        if fsm.stand_flag:
            return states
    raise RuntimeError(f"{side} run did not stand up")


def main():
    engine = PinocchioEngine(pin.buildModelFromUrdf(ASSETS + "go2.urdf", pin.JointModelFreeFlyer()))
    states = record(engine, "CW") + record(engine, "CCW")

    with open(OUTPUT, "w") as f:
        def write(*arrays):
            for a in arrays:
                f.write(" ".join(f"{x:.17g}" for x in np.ravel(a)) + "\n")

        limits = engine.get_joint_limits()
        write(engine.robot_mass, limits[:, 0], limits[:, 1], engine.get_torque_limits())
        f.write(f"{len(states)}\n")

        for rs in states:
            # Go2Sim rotates this velocity with MuJoCo's xmat, which is one physics
            # step (1 ms) older than the quaternion. Use the quaternion instead.
            rs.b_vel_b = pin.Quaternion(rs.epsilon).matrix().T @ rs.b_vel
            engine.update(rs)
            write(rs.b_pos, rs.b_vel, rs.epsilon, rs.omega, rs.q, rs.dq)
            write(engine.get_base_rot_mtx(), engine.com(), engine.vcom(), engine.centroidal_inertia(),
                  engine.com_jacobian(), engine.gravity())
            for leg in LEGS:
                for part in PARTS:
                    write(engine.frame_pos(leg, part), engine.linear_leg_jacobian(leg, part))
                middle = 0.5 * (engine.frame_pos(leg, "calf") + engine.frame_pos(leg, "foot"))
                write(engine.point_jacobian(leg, "foot", middle))

    print(f"{len(states)} states written to {OUTPUT}")


if __name__ == "__main__":
    main()
