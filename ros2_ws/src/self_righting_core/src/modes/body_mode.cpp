#include "self_righting_core/modes/body_mode.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace self_righting
{

namespace
{

constexpr double G = 9.81;  // m/s^2

// d(quaternion x, y, z, w)/dt = matrix * angular velocity in the world frame
Eigen::Matrix<double, 4, 3> quaternion_rate(const Eigen::Quaterniond & q)
{
    Eigen::Matrix<double, 4, 3> m;
    m << q.w(), q.z(), -q.y(),
        -q.z(), q.w(), q.x(),
        q.y(), -q.x(), q.w(),
        -q.x(), -q.y(), -q.z();
    return 0.5 * m;
}

}  // namespace

BodyMode::BodyMode(int horizon, int states, int hard, int soft, const LegRoles & roles)
: Mode(horizon, states, hard, soft),
  roles_(roles),
  Ac_(Eigen::MatrixXd::Zero(states, states)),
  Bc_(Eigen::MatrixXd::Zero(states, 12))
{
}

bool BodyMode::update_body(
    const RobotModel & model, const RobotState & state, const Vector12 & q_ref)
{
    if (!build_gamma(model, roles_, gamma_))
    {
        return false;
    }

    // The joint torque gives the contact forces: force = -torque_to_force * torque.
    // Acceleration of the CoM and of the rotation for each Nm of the joints:
    Eigen::Matrix<double, 6, 12> acceleration;
    acceleration.setZero();
    for (const Leg leg : LEGS)
    {
        acceleration.topRows<3>() -= gamma_.torque_to_force.middleRows<3>(3 * leg) / model.mass();
    }
    acceleration.bottomRows<3>() = model.centroidal_inertia().inverse() *
                                   gamma_.contact_skew.transpose() * gamma_.torque_to_force;

    // torque = kp (q_ref - q) - kd dq,  dq = gamma_l com_velocity - gamma_a omega
    const Eigen::Matrix<double, 6, 12> stiffness = acceleration * kp_.asDiagonal();
    const Eigen::Matrix<double, 6, 12> damping = acceleration * kd_.asDiagonal();
    Ac_.setZero();
    Bc_.setZero();
    Ac_.block<6, 3>(COM_VELOCITY, COM_VELOCITY) = -damping * gamma_.gamma_l;
    Ac_.block<6, 3>(COM_VELOCITY, ANGULAR_VELOCITY) = damping * gamma_.gamma_a;
    Ac_.block<6, 12>(COM_VELOCITY, JOINTS) = -stiffness;
    Bc_.topRows<6>() = stiffness;
    Ac_(COM_VELOCITY + 2, GRAVITY) = 1.0;

    Ac_.block<12, 3>(JOINTS, COM_VELOCITY) = gamma_.gamma_l;
    Ac_.block<12, 3>(JOINTS, ANGULAR_VELOCITY) = -gamma_.gamma_a;
    Ac_.block<12, 12>(JOINTS, JOINTS) = -free_joint_speed_.asDiagonal().toDenseMatrix();
    Bc_.middleRows<12>(JOINTS) = free_joint_speed_.asDiagonal();

    Ac_.block<3, 3>(COM, COM_VELOCITY).setIdentity();
    Ac_.block<4, 3>(ORIENTATION, ANGULAR_VELOCITY) = quaternion_rate(state.orientation);

    problem_.s0.head<BODY_STATES>() << model.com_velocity(), state.angular_velocity, state.q,
        model.com(), state.orientation.coeffs(), -G;
    problem_.s0.tail<12>() = q_ref;
    return true;
}

Eigen::MatrixXd BodyMode::torque_matrix() const
{
    const Vector12 stiffness = kp_.array() - kd_.array() * free_joint_speed_.array();

    Eigen::MatrixXd T = Eigen::MatrixXd::Zero(12, states_ + 12);
    T.middleCols<3>(COM_VELOCITY) = -(kd_.asDiagonal() * gamma_.gamma_l);
    T.middleCols<3>(ANGULAR_VELOCITY) = kd_.asDiagonal() * gamma_.gamma_a;
    T.middleCols<12>(JOINTS) = -stiffness.asDiagonal().toDenseMatrix();
    T.rightCols<12>() = stiffness.asDiagonal();
    return T;
}

void BodyMode::limit_com_and_cp(int row, const HalfPlanes & region, double omega_0)
{
    const int count = static_cast<int>(region.A.rows());
    const int cp_row = row + count;
    problem_.C_hard.block(row, COM, count, 2) = region.A;
    problem_.C_hard.block(cp_row, COM, count, 2) = region.A;
    problem_.C_hard.block(cp_row, COM_VELOCITY, count, 2) = region.A / omega_0;

    problem_.hard_min.segment(row, 2 * count).setConstant(-std::numeric_limits<double>::infinity());
    problem_.hard_max.segment(row, 2 * count) << region.b, region.b;
}

double BodyMode::pendulum_frequency(const Points & contacts, const Eigen::Vector3d & com)
{
    double height = 0.0;
    for (const Eigen::Vector3d & contact : contacts)
    {
        height += contact.z() / static_cast<double>(contacts.size());
    }
    return std::sqrt(G / std::max(com.z() - height, 1e-6));
}

}  // namespace self_righting
