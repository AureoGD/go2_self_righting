#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

#include "go2_state_estimator/robot_shape.hpp"
#include "self_righting_core/types.hpp"

namespace self_righting
{

// What the robot measures (/lowstate). Joints in Unitree order.
struct SensorData
{
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d gyroscope = Eigen::Vector3d::Zero();      // rad/s, body frame
    Eigen::Vector3d accelerometer = Eigen::Vector3d::Zero();  // m/s^2, body frame, with gravity

    Vector12 q = Vector12::Zero();
    Vector12 dq = Vector12::Zero();
    Vector12 torque = Vector12::Zero();
};

// State of the robot on a flat floor, horizontal or a slope, through the
// origin. Works in any posture, also upside down:
//
//   floor     the face of the robot's convex hull under the CoM, while the
//             robot is nearly still
//   height    the lowest point of the robot (along the normal of the floor)
//             is on the floor
//   velocity  integral of the accelerometer, corrected with the points on the
//             floor, which do not move (Kalman filter)
//   feet      the joint torques that the motion without contact does not
//             explain give the force on each foot
//
// The horizontal position is only the integral of the velocity, so it drifts.
// The controller does not need it.
class StateEstimator
{
public:
    explicit StateEstimator(const std::string & urdf_path);

    // Call for every new measurement, `dt` seconds after the last one
    const RobotState & update(const SensorData & sensors, double dt);

    void reset();

    const RobotState & state() const { return state_; }

    // Normal force of the floor on each foot (N), in Leg order
    const std::array<double, 4> & foot_forces() const { return foot_forces_; }

    // Normal of the floor (world axes). The floor is the plane through the
    // origin with this normal.
    const Eigen::Vector3d & floor_normal() const { return normal_; }

private:
    void update_kinematics(const SensorData & sensors);
    void update_base(const SensorData & sensors, double dt);
    void update_plane(double dt);
    void update_feet(const SensorData & sensors, double dt);

    pinocchio::Model model_;  // without gravity: the accelerometer measures it
    pinocchio::Data data_;
    std::array<pinocchio::JointIndex, 13> bodies_{};  // in the order of Disc::body
    std::array<int, 4> q_index_{};
    std::array<int, 4> v_index_{};
    Eigen::VectorXd q_;
    Eigen::VectorXd v_;
    Eigen::VectorXd a_;

    std::vector<Disc> shape_;

    RobotState state_;
    std::array<double, 4> foot_forces_{};
    std::optional<Eigen::Vector3d> imu_velocity_;  // empty before the first measurement
    double variance_{0.0};                         // of each component of imu_velocity_
    Eigen::Vector3d normal_ = Eigen::Vector3d::UnitZ();  // of the floor
};

}  // namespace self_righting
