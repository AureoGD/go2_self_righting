# self_righting_core

The RGC-MPC self-righting controller of the Go2 as a plain C++ library, without ROS.

## Build

HPIPM must be built once, from the root of the repository:

```bash
mkdir -p dependencies && vcs import dependencies < dependencies.repos
./build_hpipm.sh          # options for the robot's ARM computer are in the script
```

Pinocchio 3 must be installed. Then, in `ros2_ws`:

```bash
colcon build --symlink-install --packages-select self_righting_core
colcon test --packages-select self_righting_core && colcon test-result --verbose
```

## Test data

The tests compare the library with the Python controller in `reference/python_rgc_mpc`.
`export_test_data.py`, in that folder, writes the files of `test/data`.
