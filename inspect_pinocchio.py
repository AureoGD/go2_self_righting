
import numpy as np
import pinocchio as pin

urdf = (
    "/home/CCT/9791086/unitree_sim/"
    "ros2_ws/src/unitree_description/urdf/go2.urdf"
)

model = pin.buildModelFromUrdf(
    urdf,
    pin.JointModelFreeFlyer()
)

# Unitree -> Pinocchio mapping
robot_to_pin_q = [10, 11, 12, 7, 8, 9, 16, 17, 18, 13, 14, 15]
robot_to_pin_v = [9, 10, 11, 6, 7, 8, 15, 16, 17, 12, 13, 14]

# Test input in Unitree order
robot_q = np.arange(12, dtype=float)
robot_dq = np.arange(12, dtype=float) + 100

# Initialize Pinocchio configuration and velocity
q = pin.neutral(model)
v = np.zeros(model.nv)

# Convert Unitree -> Pinocchio
for i in range(12):
    q[robot_to_pin_q[i]] = robot_q[i]
    v[robot_to_pin_v[i]] = robot_dq[i]

# Convert Pinocchio -> Unitree
recovered_q = np.array([q[idx] for idx in robot_to_pin_q])
recovered_dq = np.array([v[idx] for idx in robot_to_pin_v])

print("Original q: ", robot_q)
print("Recovered q:", recovered_q)

print("\nOriginal dq: ", robot_dq)
print("Recovered dq:", recovered_dq)

assert np.allclose(robot_q, recovered_q)
assert np.allclose(robot_dq, recovered_dq)

print("\nJoint mapping test PASSED!")
