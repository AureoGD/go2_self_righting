# go2_self_righting

Self-righting of the Unitree Go2 with an RGC-MPC controller, in C++ for the
robot's onboard computer. The robot starts fallen, upside down or on its side,
and stands up on flat ground or on slopes up to 20°.

The controller is a C++ port of a Python prototype (in
`reference/python_rgc_mpc`), with the same QP and cost. The core, the state
machine and the estimator are plain C++ libraries without ROS. ROS 2
(Humble) and ros2_control only connect them to the robot and to the
simulator.

```
/lowstate -> go2_state_estimator (500 Hz) -> self_righting_fsm -> self_righting_core MPC (100 Hz)
          -> /lvlctrl_ref -> lvlctrl joint PD (500 Hz) -> /lowcmd
```

## Packages

All packages are in `ros2_ws/src`.

| Package | ROS | What it does |
|---|---|---|
| `self_righting_core` | no | The RGC-MPC controller: one class per mode (and side), the robot model (Pinocchio), the constraints and the QP solved with HPIPM. Gives the joint references of each control step. |
| `self_righting_fsm` | no | State machine that chooses the mode: Hold → GoSafe → Prepare → Roll → Swing → Settle → Prone → StandUp. Transitions depend only on the state of the robot, never on time. |
| `go2_state_estimator` | no | State of the robot from the IMU and the joint sensors only: orientation, floor plane, height, velocity and foot contacts. Works in any posture, also upside down. |
| `self_righting_sim` | no | Tests the controller in MuJoCo from 240 fallen poses, with the exact state or the estimated one, sensor noise and the PD delay of the robot (`run_tests`). |
| `self_righting_controller` | yes | ros2_control controller that runs the estimator, the FSM and the MPC together and sends the references to `lvlctrl`. Started and stopped with services. |
| `lvlctrl` | yes | ros2_control joint PD with gravity compensation at 500 Hz: reads `/lowstate` and `/lvlctrl_ref`, sends torques in `/lowcmd`. Also measures its own delay. |
| `lvlctrl_msgs` | yes | The reference message of `lvlctrl` (`LvlCtrlRef`). |
| `unitree_description` | yes | URDF and meshes of the Go2. |
| `unitree_bringup` | yes | Launch file of the Unitree MuJoCo simulator. |

Each package with more to say has its own README.

## Other files

| Path | What it is |
|---|---|
| `reference/python_rgc_mpc` | The Python controller that the C++ code matches. `export_test_data.py` writes the test data of `self_righting_core`; `run_tests.py` runs the Python version of the pose tests. |
| `dependencies.repos` | Exact versions of the external repositories: Unitree MuJoCo, ROS 2 and SDK 2, BLASFEO and HPIPM. |
| `patches/unitree_mujoco.patch` | Change to Unitree MuJoCo needed to build it here. |
| `build_hpipm.sh` | Builds BLASFEO and HPIPM (options for the robot's ARM computer are in the script). |
| `setup_ros2.sh` | Sources ROS 2, the Unitree workspace and this workspace. |
| `inspect_pinocchio.py` | Checks the joint order between the Unitree topics and Pinocchio. |

## Build

Requirements: Ubuntu 22.04, ROS 2 Humble, Pinocchio 3, MuJoCo, Eigen and
`vcstool`. The scripts and launch files expect the repository in
`~/unitree_sim`.

```bash
git clone git@github.com:AureoGD/go2_self_righting.git ~/unitree_sim
cd ~/unitree_sim
mkdir -p dependencies && vcs import dependencies < dependencies.repos
git -C dependencies/unitree_mujoco apply ../../patches/unitree_mujoco.patch
./build_hpipm.sh

cd ros2_ws
colcon build --symlink-install
colcon test && colcon test-result --verbose
```

The Unitree MuJoCo simulator and `unitree_ros2` are built as their own
READMEs describe.

## Run

Pose tests in MuJoCo, without ROS:

```bash
cd ~/unitree_sim && source setup_ros2.sh && cd ros2_ws
build/self_righting_sim/run_tests --poses 240 --estimator 1 --noise 1 --delay 3
```

Full ROS 2 setup with the Unitree simulator:

```bash
cd ~/unitree_sim && source setup_ros2.sh
ros2 launch self_righting_controller simulation.launch.py
ros2 service call /self_righting_controller/start std_srvs/srv/Trigger
```

## Status

- Flat ground and slopes up to 15°: all 120 test poses stand up with the
  estimator, sensor noise and a 3 ms delay. At 20°, 79 of 120.
- Not ready for the real robot yet: there are no limits of time, temperature
  or posture, and a failed MPC solve only freezes the joint references for
  that step.
