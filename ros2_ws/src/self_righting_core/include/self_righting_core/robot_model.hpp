#pragma once

#include <array>
#include <string>

#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

#include "self_righting_core/types.hpp"

namespace self_righting
{

// Go2 kinematics and dynamics (Pinocchio). Call update() once per control
// step, then read the quantities. Results are in the world frame and joints
// are in Unitree order.
class RobotModel
{
public:
    explicit RobotModel(const std::string & urdf_path);

    void update(const RobotState & state);

    // Centre of mass
    Eigen::Vector3d com() const { return data_.com[0]; }
    Eigen::Vector3d com_velocity() const { return data_.vcom[0]; }
    Matrix3x12 com_jacobian() const;
    Eigen::Matrix3d centroidal_inertia() const { return data_.Ig.inertia().matrix(); }

    // Legs: position and linear Jacobian with respect to that leg's 3 joints
    Eigen::Vector3d position(Leg leg, Part part) const;
    Eigen::Matrix3d jacobian(Leg leg, Part part) const;

    // Same Jacobian for any point (world frame) fixed to the calf and foot
    Eigen::Matrix3d calf_point_jacobian(Leg leg, const Eigen::Vector3d & point) const;

    Vector12 gravity() const;
    Eigen::Matrix3d base_rotation() const { return base_rotation_; }

    double mass() const { return mass_; }
    const Vector12 & q_min() const { return q_min_; }
    const Vector12 & q_max() const { return q_max_; }
    const Vector12 & torque_max() const { return torque_max_; }

private:
    pinocchio::FrameIndex frame(Leg leg, Part part) const
    {
        return frames_[leg][static_cast<std::size_t>(part)];
    }

    // Linear and angular Jacobian of a frame for the leg's 3 joints
    Eigen::Matrix<double, 6, 3> frame_jacobian(Leg leg, Part part) const;

    pinocchio::Model model_;
    mutable pinocchio::Data data_;  // Pinocchio getters take a non-const Data

    std::array<std::array<pinocchio::FrameIndex, 4>, 4> frames_{};
    std::array<int, 4> q_index_{};  // first joint of each leg in Pinocchio's q
    std::array<int, 4> v_index_{};  // and in its v

    Eigen::VectorXd q_;
    Eigen::VectorXd v_;
    Eigen::Matrix3d base_rotation_ = Eigen::Matrix3d::Identity();

    double mass_{0.0};
    Vector12 q_min_;
    Vector12 q_max_;
    Vector12 torque_max_;
};

}  // namespace self_righting
