#pragma once

#include <array>
#include <vector>

#include <Eigen/Dense>

namespace self_righting
{

using Vector12 = Eigen::Matrix<double, 12, 1>;
using Matrix3x12 = Eigen::Matrix<double, 3, 12>;
using Points = std::vector<Eigen::Vector3d>;

// Unitree motor order. Every 12-vector is [FR, FL, RR, RL] x [hip, thigh, calf].
enum Leg { FR, FL, RR, RL };
constexpr std::array<Leg, 4> LEGS = {FR, FL, RR, RL};

enum class Part { HIP, THIGH, CALF, FOOT };

// Direction of the self-righting. CW rolls over the right legs, CCW over the left.
enum class Side { CW, CCW };

// Measured or estimated state. Vectors are in the world frame.
struct RobotState
{
    Eigen::Vector3d base_position = Eigen::Vector3d::Zero();
    Eigen::Vector3d base_velocity = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();

    Vector12 q = Vector12::Zero();
    Vector12 dq = Vector12::Zero();
};

}  // namespace self_righting
