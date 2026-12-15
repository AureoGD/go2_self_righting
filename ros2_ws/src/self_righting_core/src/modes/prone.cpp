#include "self_righting_core/modes/prone.hpp"

#include <cmath>

namespace self_righting
{

namespace
{

constexpr double ARRIVED = 0.20;  // rad

}  // namespace

Prone::Prone(Side side) : JointMode(0), legs_(side_legs(side))
{
    Vector12 input_weight;
    input_weight.segment<3>(3 * legs_.pivot_front).setConstant(150.0);
    input_weight.segment<3>(3 * legs_.pivot_rear).setConstant(75.0);
    input_weight.segment<3>(3 * legs_.free_front).setConstant(37.5);
    input_weight.segment<3>(3 * legs_.free_rear).setConstant(37.5);
    problem_.Q.assign(horizon_, 1.25 * Eigen::MatrixXd::Identity(12, 12));
    problem_.R.assign(horizon_, input_weight.asDiagonal());
}

bool Prone::arrived(const RobotState & state, int joint_a, int joint_b) const
{
    return std::abs(target_[joint_a] - state.q[joint_a]) < ARRIVED &&
           std::abs(target_[joint_b] - state.q[joint_b]) < ARRIVED;
}

bool Prone::build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref)
{
    const int front_calf = 3 * legs_.free_front + 2;
    const int rear_calf = 3 * legs_.free_rear + 2;
    const int front_hip = 3 * legs_.pivot_front;
    const int rear_hip = 3 * legs_.pivot_rear;

    // More than one stage can pass in the same step.
    if (stage_ == Stage::START)
    {
        target_ = state.q;
        target_[front_calf] = -2.6;
        target_[rear_calf] = -2.6;
        stage_ = Stage::FOLD_FREE_CALVES;
    }
    if (stage_ == Stage::FOLD_FREE_CALVES && arrived(state, front_calf, rear_calf))
    {
        target_[front_hip] = 0.0;
        target_[rear_hip] = 0.0;
        stage_ = Stage::CENTER_PIVOT_HIPS;
    }
    if (stage_ == Stage::CENTER_PIVOT_HIPS && arrived(state, front_hip, rear_hip))
    {
        target_ << -0.5, 1.4, -2.7, 0.5, 1.4, -2.7, -0.5, 1.4, -2.7, 0.5, 1.4, -2.7;
        stage_ = Stage::FOLD_LEGS;
    }
    if (stage_ == Stage::FOLD_LEGS && (target_ - state.q).norm() < ARRIVED)
    {
        target_ << 0.0, 1.3, -2.7, 0.0, 1.3, -2.7, 0.0, 1.3, -2.7, 0.0, 1.3, -2.7;
        stage_ = Stage::FINAL;
    }
    set_target(target_);
    status_.prone_finished = stage_ == Stage::FINAL;

    return JointMode::build(model, state, q_ref);
}

}  // namespace self_righting
