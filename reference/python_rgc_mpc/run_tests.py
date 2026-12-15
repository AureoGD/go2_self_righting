"""Run the Python controller on recorded fallen poses and count the successes.

Build the HPIPM solver once, then run:

    PYTHON=~/mujoco_sr/.venv/bin/python control/self_righting/rgc_mpc_cpp/build.sh
    ~/mujoco_sr/.venv/bin/python run_tests.py [--ics 40] [--friction 0.6]
"""
import os
os.environ.setdefault("OMP_NUM_THREADS", "1")

import argparse
import json
from collections import Counter
from functools import partial
from multiprocessing import Pool

import mujoco
import numpy as np
import pinocchio as pin

from control.self_righting.rgc_mpc_cpp import SchedulerRGCMPCHpipm
from fsm.self_righting_fsm import Controller, RobotStatus, SelfRightingFSM
from sim.engine.pinocchio_engine import PinocchioEngine
from sim.go2_sim import Go2Sim

ASSETS = "sim/assets/unitree_go2/"
MAX_TICKS = 1200
SETTLE_TICKS = 100  # the robot falls and settles before the FSM starts


def run(ic, friction=None):
    engine = PinocchioEngine(pin.buildModelFromUrdf(ASSETS + "go2.urdf", pin.JointModelFreeFlyer()))
    model = mujoco.MjModel.from_xml_path(ASSETS + "scene.xml")
    if friction is not None:
        model.geom_friction[:, 0] = friction
    data = mujoco.MjData(model)

    sim = Go2Sim(model, data, controller=SchedulerRGCMPCHpipm(pin_engine=engine), pin_engine=engine)
    sim.debug_viz = None
    sim.reset_robot_pose(b0=[0, 0, 0.3], r0=[np.pi, 0, ic["yaw"]], q0=ic["q0"])

    fsm = SelfRightingFSM()
    status = RobotStatus(sim.state, sim.controller.task_state, sim.torque_limits, sim.joint_limits)
    start = data.time
    mode = 0
    for tick in range(MAX_TICKS):
        mode = 0 if tick < SETTLE_TICKS else fsm.update(status)
        sim.simulation_loop(mode)
        if fsm.stand_flag:
            break

    upright = data.xmat[sim.body_id].reshape(3, 3)[2, 2] > 0.94
    return fsm.stand_flag and upright, data.time - start, Controller(mode).name


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--ics", type=int, default=40)
    parser.add_argument("--friction", type=float, default=None, help="default: the values in go2.xml")
    args = parser.parse_args()

    with open("evaluation/ics/ics_v2.json") as f:
        ics = json.load(f)["ics"]
    ics = ics[::max(1, len(ics) // args.ics)][:args.ics]

    with Pool() as pool:
        results = pool.map(partial(run, friction=args.friction), ics)

    times = [t for ok, t, _ in results if ok]
    print(f"stood up: {len(times)}/{len(results)}", end="")
    print(f", median simulated time {np.median(times):.2f} s" if times else "")
    stuck = Counter(mode for ok, _, mode in results if not ok)
    if stuck:
        print("stuck in:", dict(stuck))


if __name__ == "__main__":
    main()
