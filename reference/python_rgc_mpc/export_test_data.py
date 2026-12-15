"""Write the data that tests self_righting_core and self_righting_fsm against this Python code.

    ~/mujoco_sr/.venv/bin/python export_test_data.py

Records states along one CW and one CCW self-righting, and what each Python
class computes for them. One output file per C++ test.
"""
import copy
import json
from types import SimpleNamespace

import mujoco
import numpy as np
import pinocchio as pin

from control.self_righting.rgc_mpc_cpp import SchedulerRGCMPCHpipm
from control.self_righting.rgc_mpc_cpp.hpipm_mode import HpipmSolverMixin
from control.self_righting.rgc_mpc_solution.constraints.capture_point import CapturePointConstraint
from control.self_righting.rgc_mpc_solution.constraints.chebyshev_center import ChebyshevCenterSolver
from control.self_righting.rgc_mpc_solution.constraints.pyramid_friction import pyramid_friction
from control.self_righting.rgc_mpc_solution.constraints.self_collision import self_collision_constraints
from control.self_righting.rgc_mpc_solution.constraints.support_polytope import support_polytope
from control.self_righting.rgc_mpc_solution.modes.roll_ccw import RollCCW
from control.self_righting.rgc_mpc_solution.modes.settle_ccw import SettleCCW
from control.self_righting.rgc_mpc_solution.utils.build_gamma_star import (CONFIGS, FOOT, FROZEN, PIVOT,
                                                                            REFERENCE, GammaBuilder)
from control.self_righting.rgc_mpc_solution.utils.epsilon_reference import eps_reference
from control.self_righting.rgc_mpc_solution.utils.geometry import plane_normal
from control.self_righting.rgc_mpc_solution.utils.swing_planner import SwingFootPlanner
from fsm.self_righting_fsm import RobotStatus, SelfRightingFSM
from sim.engine.pinocchio_engine import PinocchioEngine
from sim.go2_sim import Go2Sim
from sim.utils.transforms import quat_to_euler

ASSETS = "sim/assets/unitree_go2/"
OUTPUT = "../../ros2_ws/src/self_righting_core/test/data/"
FSM_OUTPUT = "../../ros2_ws/src/self_righting_fsm/test/data/"
SIM_OUTPUT = "../../ros2_ws/src/self_righting_sim/data/"
LEGS = ["FR", "FL", "RR", "RL"]
PARTS = ["hip", "thigh", "calf", "foot"]


class ConsistentSim(Go2Sim):
    """Go2Sim rotates the base velocity with MuJoCo's xmat, which is one physics
    step (1 ms) older than the quaternion. This one uses the quaternion."""

    def _update_robot_state_from_mujoco(self):
        super()._update_robot_state_from_mujoco()
        rotation = pin.Quaternion(self.rs.epsilon).matrix()
        self.rs.b_vel_b = rotation.T @ self.rs.b_vel
        self.rs.omega = rotation @ self.rs.omega_b


def create_sim(engine, q0):
    model = mujoco.MjModel.from_xml_path(ASSETS + "scene.xml")
    sim = ConsistentSim(model, mujoco.MjData(model), SchedulerRGCMPCHpipm(pin_engine=engine), engine)
    sim.debug_viz = None
    sim.reset_robot_pose(b0=[0, 0, 0.3], r0=[np.pi, 0, 0.3], q0=q0)
    return sim


def record_go_safe(engine):
    # In the complete runs the legs are already in the safe position.
    sim = create_sim(engine, q0=[0.2, 2.5, -1.2, -0.1, 0.5, -1.5, -0.4, 1.0, -1.0, 0.3, 3.0, -1.8])
    for tick in range(200):
        sim.simulation_loop(0 if tick < 100 else 1)


def record(engine, side, every=20, commands=None):
    """Runs a complete self-righting and returns some of its states. If commands is
    a list, adds to it the inputs and outputs of the controller in every step."""
    sim = create_sim(engine, q0=[0.7, 1.4, -2.6, -0.7, 1.4, -2.6] * 2)
    if commands is not None:
        before_step = sim.controller.before_step

        def step_and_record(state, action):
            inputs = copy.deepcopy((state.robot, state.low_level.tau, state.low_level.qr))
            before_step(state, action)
            low_level = state.low_level
            commands.append((*inputs, action, *copy.deepcopy((low_level.qr, low_level.Kp, low_level.Kd))))

        sim.controller.before_step = step_and_record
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


# Contacts of StandUp, Settle, Roll and Swing, in the order the modes use. The
# CCW ones are the same with left and right swapped.
CONTACTS = [
    ["FR foot", "FL foot", "RR foot", "RL foot"],
    ["FR thigh", "FL foot", "RR thigh", "RL foot"],
    ["FR foot", "FL thigh", "RR foot", "RL thigh"],
    ["RR thigh", "RR foot", "FR foot", "FR thigh", "RL foot"],
    ["RL thigh", "RL foot", "FL foot", "FL thigh", "RR foot"],
    ["FR foot", "FR thigh", "RR thigh", "RR foot"],
    ["FL foot", "FL thigh", "RL thigh", "RL foot"],
]


def export_contacts(engine, states):
    with open(OUTPUT + "contacts.txt", "w") as f:
        write(f, len(states) * len(CONTACTS))
        for rs in states:
            engine.update(rs)
            for names in CONTACTS:
                contacts = np.array([engine.frame_pos(*name.split()) for name in names])
                forward = engine.get_base_rot_mtx()[:, 0]
                write(f, len(contacts), contacts, forward)

                A, b, _ = support_polytope(contacts)
                edges = np.isfinite(b)
                write(f, edges.sum(), np.c_[A, b][edges])
                _, _, A, b = ChebyshevCenterSolver.solve(contacts)
                write(f, np.c_[A, b])
                C, _, _, _ = pyramid_friction(contacts, 0.8 / np.sqrt(2), R=forward)
                for i in range(len(contacts)):
                    write(f, C[5 * i:5 * i + 5, 3 * i:3 * i + 3])


def export_calf_distances(engine, states):
    # Random legs as well: in the recorded ones the calves are far apart.
    rng = np.random.default_rng(0)
    limits = engine.get_joint_limits()
    states = copy.deepcopy(states)
    for rs in copy.deepcopy(states):
        rs.q = rng.uniform(limits[:, 0], limits[:, 1])
        states.append(rs)

    pairs = [(a, b) for i, a in enumerate(LEGS) for b in LEGS[i + 1:]]
    with open(OUTPUT + "calf_distances.txt", "w") as f:
        write(f, len(states))
        for rs in states:
            engine.update(rs)
            jacobian, minus_distance = self_collision_constraints(engine, pairs, radius=0, d_safe=0)
            write_state(f, rs)
            write(f, jacobian, -minus_distance)


def export_capture_point(engine, runs):
    rng = np.random.default_rng(0)
    with open(OUTPUT + "capture_point.txt", "w") as f:
        write(f, 2 * len(runs))
        for side, states in runs.items():
            legs = ("FR", "RR") if side == "CW" else ("FL", "RL")
            steps = []
            for rs in states:
                engine.update(rs)
                steps.append([*(engine.frame_pos(leg, "thigh") for leg in legs), engine.com(), engine.vcom()])

            # Also move the CoM back and forth over the axis, to test the crossings
            front, rear = np.array([0.19, 0.11, 0.07]), np.array([-0.2, 0.13, 0.07])
            noisy = [[front, rear, np.array([0, 0.12 + rng.uniform(-0.006, 0.006), 0.15]),
                      rng.uniform(-0.05, 0.05, 3)] for _ in range(60)]

            for sequence in (steps, noisy):
                constraint = CapturePointConstraint(side)
                write(f, [0 if side == "CW" else 1, len(sequence)])
                for front, rear, com, vcom in sequence:
                    constraint.update_geometry(front, rear, com)
                    constraint.update_crossings(constraint.capture_point(com, vcom), com)
                    write(f, front, rear, com, vcom, *constraint.constraint_row(),
                          float(constraint.cp_crossed), float(constraint.com_crossed))


def export_orientation_reference(engine, states):
    rng = np.random.default_rng(0)
    with open(OUTPUT + "orientation_reference.txt", "w") as f:
        write(f, 2 * len(states))
        for rs in states:
            engine.update(rs)
            contacts = np.array([engine.frame_pos(*name.split()) for name in CONTACTS[1]])
            random = rng.normal(size=4)
            for points, quat in ((contacts, rs.epsilon), (rng.uniform(-0.3, 0.3, (4, 3)),
                                                          random / np.linalg.norm(random))):
                yaw = quat_to_euler(quat, order="xyzw")[2]
                normal, _ = plane_normal(points)
                write(f, len(points), points, quat, normal)
                write(f, eps_reference(current_yaw=yaw, plane_normal=normal, current_epsilon=quat)[0])
                write(f, eps_reference(current_yaw=yaw, current_epsilon=quat)[0])


def export_swing_planner(engine, runs):
    rng = np.random.default_rng(0)
    with open(OUTPUT + "swing_planner.txt", "w") as f:
        write(f, 2 * len(runs))
        for side, states in runs.items():
            names, free = (CONTACTS[5], ("FL", "RL")) if side == "CW" else (CONTACTS[6], ("FR", "RR"))

            def planner_inputs(rs):
                engine.update(rs)
                return (np.array([engine.frame_pos(*name.split()) for name in names]),
                        engine.frame_pos(free[0], "foot"), engine.frame_pos(free[1], "foot"))

            def write_step(planner, contacts, front, rear, first):
                planner.update_geometry(front, rear, contacts) if first else planner.update_endpoints(contacts)
                ref_front, error_front = planner.get_front_ref(front)
                ref_rear, error_rear = planner.get_rear_ref(rear)
                write(f, len(contacts), contacts, front, rear, ref_front, ref_rear, error_front, error_rear)
                return ref_front, ref_rear

            # The recorded run
            planner = SwingFootPlanner(N=20, dt=0.01, R=0.30)
            write(f, len(states))
            for i, rs in enumerate(states):
                write_step(planner, *planner_inputs(rs), first=i == 0)

            # Feet that follow the reference while the contacts move a little
            planner = SwingFootPlanner(N=20, dt=0.01, R=0.30)
            contacts, front, rear = planner_inputs(states[9])
            write(f, 60)
            for i in range(60):
                moved = contacts + rng.uniform(-0.005, 0.005, contacts.shape)
                ref_front, ref_rear = write_step(planner, moved, front, rear, first=i == 0)
                front, rear = front + 0.1 * (ref_front[0] - front), rear + 0.1 * (ref_rear[0] - rear)


def use_cw_values_in_ccw():
    """The C++ modes use the values of the CW side on both sides. In Python two of
    the CCW ones are different: the foot force limit of Roll and a weight of Settle."""
    roll_init, settle_init = RollCCW.__init__, SettleCCW.__init__

    def init_roll(self, *args, **kwargs):
        roll_init(self, *args, **kwargs)
        self.f_u[4] = 200

    def init_settle(self, *args, **kwargs):
        settle_init(self, *args, **kwargs)
        self.wcs = np.tile(0.5 * np.repeat([5, 0.01, 5, 0.01], 5), self.N)

    RollCCW.__init__, SettleCCW.__init__ = init_roll, init_settle


def record_mpc_problems(problems):
    """From now on, add every QP that a mode solves to problems[mode], with its inputs."""
    solve_qp = HpipmSolverMixin.solve_qp

    def solve_and_record(mode):
        result = solve_qp(mode)
        name = mode.python_mode.__name__
        inputs = copy.deepcopy((mode.rs, mode.cs.tau, mode.cs.qr))
        problems.setdefault(name, []).append((copy.deepcopy(mode._hp_args), mode.nch, result.hpipm["U"].copy(), inputs))
        return result

    HpipmSolverMixin.solve_qp = solve_and_record


def export_mpc_problems(problems):
    with open(OUTPUT + "mpc_problems.txt", "w") as f:
        # First, middle and last problem of every mode
        write(f, 3 * len(problems))
        for name, recorded in problems.items():
            for i in (0, len(recorded) // 2, len(recorded) - 1):
                qp, hard, U, _ = recorded[i]
                N, (ny, ns) = len(qp["ref"]), (len(qp["Cy"]), qp["C"].shape[0] - hard)
                f.write(f"{name}_{i} {N} {len(qp['A'])} {qp['B'].shape[1]} {hard} {ns} {ny}\n")
                write(f, qp["A"], qp["B"], qp["x0"], qp["Cy"], qp["ref"])
                for k in range(N):
                    write(f, qp["Qy"][k * ny:(k + 1) * ny], qp["R"][12 * k:12 * k + 12])

                # Python keeps C A instead of C. The limits are equal in all steps.
                C = np.linalg.solve(qp["A"].T, qp["C"].T).T
                assert all(np.ptp(np.nan_to_num(qp[key]), axis=0).max(initial=0) == 0 for key in ("lg", "ug", "zl"))
                write(f, C[:hard], qp["lg"][0, :hard], qp["ug"][0, :hard])
                write(f, C[hard:], qp["lg"][0, hard:], qp["ug"][0, hard:], qp["zl"][0], U)


def export_modes(problems):
    with open(OUTPUT + "modes.txt", "w") as f:
        write(f, len(problems))
        for name, recorded in problems.items():
            f.write(f"{name} {len(recorded)}\n")
            for _, _, U, (rs, tau, q_ref) in recorded:
                write_state(f, rs)
                write(f, tau, q_ref, U[0])


def export_scheduler(commands):
    with open(OUTPUT + "scheduler.txt", "w") as f:
        write(f, len(commands))
        for run in commands.values():
            write(f, len(run), run[0][2])  # q_ref before the first step
            for rs, tau, _, action, q_ref, kp, kd in run:
                write_state(f, rs)
                write(f, tau, rs.foot_touching, action, q_ref, kp, kd)


def export_fsm_side():
    """Side that the FSM chooses for a robot on its back, leaning a little."""
    rng = np.random.default_rng(0)
    with open(FSM_OUTPUT + "side.txt", "w") as f:
        write(f, 200)
        for _ in range(200):
            roll = np.pi + rng.choice([0.05, 0.5]) * rng.uniform(-1, 1)
            quat = pin.Quaternion(pin.rpy.rpyToMatrix(roll, rng.uniform(-0.2, 0.2), rng.uniform(-3, 3))).coeffs()
            robot = SimpleNamespace(rpy=quat_to_euler(quat, order="xyzw"))
            write(f, quat, RobotStatus.roll_cw.fget(SimpleNamespace(rs=robot)))


def export_start_poses():
    """One line per pose: yaw and the 12 joint angles."""
    with open("evaluation/ics/ics_v2.json") as poses, open(SIM_OUTPUT + "start_poses.txt", "w") as f:
        for ic in json.load(poses)["ics"]:
            print(ic["yaw"], *ic["q0"], file=f)


def main():
    engine = PinocchioEngine(pin.buildModelFromUrdf(ASSETS + "go2.urdf", pin.JointModelFreeFlyer()))
    use_cw_values_in_ccw()
    problems = {}
    record_mpc_problems(problems)
    record_go_safe(engine)
    runs = {}
    commands = {}
    for side in ("CW", "CCW"):
        commands[side] = []
        runs[side] = record(engine, side, commands=commands[side])
        # StandUp has no side, but it keeps its first height: do not join two runs
        problems["StandUp" + side] = problems.pop("StandUp")
    states = runs["CW"] + runs["CCW"]

    export_robot_model(engine, states)
    export_gamma_builder(engine, states)
    export_contacts(engine, states)
    export_calf_distances(engine, states)
    export_capture_point(engine, runs)
    export_orientation_reference(engine, states)
    export_swing_planner(engine, runs)
    export_mpc_problems(problems)
    export_modes(problems)
    export_scheduler(commands)
    export_fsm_side()
    export_start_poses()
    print(f"{len(states)} states written to {OUTPUT}")


if __name__ == "__main__":
    main()
