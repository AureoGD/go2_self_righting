"""Write the data that tests self_righting_core against this Python code.

    ~/mujoco_sr/.venv/bin/python export_test_data.py

Records states along one CW and one CCW self-righting, and what each Python
class computes for them. One output file per C++ test.
"""
import copy

import mujoco
import numpy as np
import pinocchio as pin

from control.self_righting.rgc_mpc_cpp import SchedulerRGCMPCHpipm
from control.self_righting.rgc_mpc_solution.utils.build_gamma_star import (CONFIGS, FOOT, FROZEN, PIVOT,
                                                                            REFERENCE, GammaBuilder)
from fsm.self_righting_fsm import RobotStatus, SelfRightingFSM
from sim.engine.pinocchio_engine import PinocchioEngine
from sim.go2_sim import Go2Sim

ASSETS = "sim/assets/unitree_go2/"
OUTPUT = "../../ros2_ws/src/self_righting_core/test/data/"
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


def write(f, *arrays):
    for a in arrays:
        f.write(" ".join(f"{x:.17g}" for x in np.ravel(a)) + "\n")


def write_state(f, rs):
    write(f, rs.b_pos, rs.b_vel, rs.epsilon, rs.omega, rs.q, rs.dq)


def export_robot_model(engine, states):
    with open(OUTPUT + "robot_model.txt", "w") as f:
        limits = engine.get_joint_limits()
        write(f, engine.robot_mass, limits[:, 0], limits[:, 1], engine.get_torque_limits(), len(states))

        for rs in states:
            engine.update(rs)
            write_state(f, rs)
            write(f, engine.get_base_rot_mtx(), engine.com(), engine.vcom(), engine.centroidal_inertia(),
                  engine.com_jacobian(), engine.gravity())
            for leg in LEGS:
                for part in PARTS:
                    write(f, engine.frame_pos(leg, part), engine.linear_leg_jacobian(leg, part))
                middle = 0.5 * (engine.frame_pos(leg, "calf") + engine.frame_pos(leg, "foot"))
                write(f, engine.point_jacobian(leg, "foot", middle))


def export_gamma_builder(engine, states):
    roles = [FOOT, PIVOT, REFERENCE, FROZEN]  # same order as LegRole in C++

    with open(OUTPUT + "gamma_builder.txt", "w") as f:
        write(f, len(states) * len(CONFIGS))
        for rs in states:
            engine.update(rs)
            for config in CONFIGS.values():
                builder = GammaBuilder(engine, config, np.ones(12), np.ones(12), 0)
                gamma_l, gamma_a, _, Sa, Jc = builder.build(engine.com(), use_gamma_e=False)
                write_state(f, rs)
                write(f, [roles.index(config[leg]) for leg in LEGS])
                write(f, gamma_l, gamma_a, Sa, Jc, np.linalg.pinv(Jc.T))


def main():
    engine = PinocchioEngine(pin.buildModelFromUrdf(ASSETS + "go2.urdf", pin.JointModelFreeFlyer()))
    states = record(engine, "CW") + record(engine, "CCW")

    for rs in states:
        # Go2Sim rotates this velocity with MuJoCo's xmat, which is one physics
        # step (1 ms) older than the quaternion. Use the quaternion instead.
        rs.b_vel_b = pin.Quaternion(rs.epsilon).matrix().T @ rs.b_vel

    export_robot_model(engine, states)
    export_gamma_builder(engine, states)
    print(f"{len(states)} states written to {OUTPUT}")


if __name__ == "__main__":
    main()
