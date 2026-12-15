#include "self_righting_core/robot_model.hpp"

#include <stdexcept>

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace self_righting
{

namespace
{

const std::array<std::string, 4> LEG_NAMES = {"FR", "FL", "RR", "RL"};
const std::array<std::string, 4> FRAME_SUFFIX = {"_hip_joint", "_thigh_joint", "_calf_joint", "_foot"};

pinocchio::Model load_model(const std::string & urdf_path)
{
    pinocchio::Model model;
    pinocchio::urdf::buildModel(urdf_path, pinocchio::JointModelFreeFlyer(), model);

    if (model.nq != 19 || model.nv != 18)
    {
        throw std::runtime_error("Expected a floating base and 12 joints in " + urdf_path);
    }
    return model;
}

}  // namespace

RobotModel::RobotModel(const std::string & urdf_path)
: model_(load_model(urdf_path)),
  data_(model_),
  q_(pinocchio::neutral(model_)),
  v_(Eigen::VectorXd::Zero(model_.nv)),
  mass_(pinocchio::computeTotalMass(model_))
{
    for (const Leg leg : LEGS)
    {
        for (std::size_t part = 0; part < FRAME_SUFFIX.size(); ++part)
        {
            const std::string name = LEG_NAMES[leg] + FRAME_SUFFIX[part];
            if (!model_.existFrame(name))
            {
                throw std::runtime_error("Frame " + name + " not found in " + urdf_path);
            }
            frames_[leg][part] = model_.getFrameId(name);
        }

        // Pinocchio keeps the 3 joints of a leg together, in hip-thigh-calf order.
        const auto hip = model_.getJointId(LEG_NAMES[leg] + "_hip_joint");
        q_index_[leg] = model_.joints[hip].idx_q();
        v_index_[leg] = model_.joints[hip].idx_v();

        q_min_.segment<3>(3 * leg) = model_.lowerPositionLimit.segment<3>(q_index_[leg]);
        q_max_.segment<3>(3 * leg) = model_.upperPositionLimit.segment<3>(q_index_[leg]);
        torque_max_.segment<3>(3 * leg) = model_.effortLimit.segment<3>(v_index_[leg]);
    }
}

void RobotModel::update(const RobotState & state)
{
    const Eigen::Quaterniond orientation = state.orientation.normalized();
    base_rotation_ = orientation.toRotationMatrix();

    // Pinocchio expects the base velocity in the body frame.
    q_.head<3>() = state.base_position;
    q_.segment<4>(3) = orientation.coeffs();  // x, y, z, w
    v_.head<3>() = base_rotation_.transpose() * state.base_velocity;
    v_.segment<3>(3) = base_rotation_.transpose() * state.angular_velocity;

    for (const Leg leg : LEGS)
    {
        q_.segment<3>(q_index_[leg]) = state.q.segment<3>(3 * leg);
        v_.segment<3>(v_index_[leg]) = state.dq.segment<3>(3 * leg);
    }

    pinocchio::ccrba(model_, data_, q_, v_);  // centroidal inertia
    pinocchio::centerOfMass(model_, data_, q_, v_);
    pinocchio::jacobianCenterOfMass(model_, data_, q_, false);
    pinocchio::computeGeneralizedGravity(model_, data_, q_);
    pinocchio::computeJointJacobians(model_, data_, q_);
    pinocchio::updateFramePlacements(model_, data_);
}

Matrix3x12 RobotModel::com_jacobian() const
{
    Matrix3x12 jacobian;
    for (const Leg leg : LEGS)
    {
        jacobian.middleCols<3>(3 * leg) = data_.Jcom.middleCols<3>(v_index_[leg]);
    }
    return jacobian;
}

Eigen::Vector3d RobotModel::position(Leg leg, Part part) const
{
    return data_.oMf[frame(leg, part)].translation();
}

Eigen::Matrix<double, 6, 3> RobotModel::frame_jacobian(Leg leg, Part part) const
{
    Eigen::Matrix<double, 6, 18> jacobian = Eigen::Matrix<double, 6, 18>::Zero();
    pinocchio::getFrameJacobian(
        model_, data_, frame(leg, part), pinocchio::LOCAL_WORLD_ALIGNED, jacobian);
    return jacobian.middleCols<3>(v_index_[leg]);
}

Eigen::Matrix3d RobotModel::jacobian(Leg leg, Part part) const
{
    return frame_jacobian(leg, part).topRows<3>();
}

Eigen::Matrix3d RobotModel::calf_point_jacobian(Leg leg, const Eigen::Vector3d & point) const
{
    const Eigen::Matrix<double, 6, 3> foot = frame_jacobian(leg, Part::FOOT);
    const Eigen::Vector3d offset = point - position(leg, Part::FOOT);

    // v_point = v_foot + omega x offset, one joint (column) at a time
    Eigen::Matrix3d jacobian;
    for (int joint = 0; joint < 3; ++joint)
    {
        const Eigen::Vector3d omega = foot.block<3, 1>(3, joint);
        jacobian.col(joint) = foot.block<3, 1>(0, joint) + omega.cross(offset);
    }
    return jacobian;
}

Vector12 RobotModel::gravity() const
{
    Vector12 torque;
    for (const Leg leg : LEGS)
    {
        torque.segment<3>(3 * leg) = data_.g.segment<3>(v_index_[leg]);
    }
    return torque;
}

}  // namespace self_righting
