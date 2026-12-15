#include "self_righting_core/modes/joint_mode.hpp"

namespace self_righting
{

namespace
{

constexpr int HORIZON = 20;
constexpr double JOINT_DAMPING = 0.1;  // Nm s/rad, friction of the joints

}  // namespace

JointMode::JointMode(int soft) : Mode(HORIZON, 12, 24, soft)
{
    // A leg in the air moves as dq/dt = speed * (q_ref - q)
    const Vector12 speed = kp_.array() / (kd_.array() + JOINT_DAMPING);
    set_dynamics(-speed.asDiagonal().toDenseMatrix(), speed.asDiagonal());

    problem_.Cy.setIdentity(12, 24);
    problem_.ref.setZero(HORIZON, 12);

    // Hard limits: q_ref and the torque kp (q_ref - q) - kd dq/dt
    const Vector12 torque = kp_.array() - kd_.array() * speed.array();
    problem_.C_hard.block<12, 12>(0, 12).setIdentity();
    problem_.C_hard.block<12, 12>(12, 0) = -torque.asDiagonal().toDenseMatrix();
    problem_.C_hard.block<12, 12>(12, 12) = torque.asDiagonal();
}

void JointMode::set_target(const Vector12 & q)
{
    problem_.ref.rowwise() = q.transpose();
}

bool JointMode::build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref)
{
    problem_.s0 << state.q, q_ref;
    problem_.hard_min << model.q_min(), -model.torque_max();
    problem_.hard_max << model.q_max(), model.torque_max();
    return true;
}

}  // namespace self_righting
