#include "self_righting_core/mode.hpp"

namespace self_righting
{

Mode::Mode(int horizon, int states, int hard, int soft)
: horizon_(horizon), states_(states), solver_({horizon, states + 12, 12, hard, soft})
{
    const int augmented = states + 12;

    problem_.A.setIdentity(augmented, augmented);
    problem_.B.setZero(augmented, 12);
    problem_.B.bottomRows<12>().setIdentity();
    problem_.s0.setZero(augmented);

    problem_.C_hard.setZero(hard, augmented);
    problem_.hard_min.setZero(hard);
    problem_.hard_max.setZero(hard);

    problem_.C_soft.setZero(soft, augmented);
    problem_.soft_min.setZero(soft);
    problem_.soft_max.setZero(soft);
    problem_.soft_weight.setZero(soft);
}

Vector12 Mode::compute(const RobotModel & model, const RobotState & state, const Vector12 & q_ref)
{
    solution_ = MpcSolution();  // FAILED
    if (build(model, state, q_ref))
    {
        solution_ = solver_.solve(problem_);
    }
    status_.solver = solution_.status;
    status_.iterations = solution_.iterations;
    if (solution_.status == SolverStatus::FAILED)
    {
        return Vector12::Zero();
    }
    return solution_.u.row(0).transpose();
}

void Mode::set_dynamics(const Eigen::MatrixXd & Ac, const Eigen::MatrixXd & Bc)
{
    problem_.A.topLeftCorner(states_, states_) =
        Eigen::MatrixXd::Identity(states_, states_) + CONTROL_PERIOD * Ac;
    problem_.A.topRightCorner(states_, 12) = CONTROL_PERIOD * Bc;
}

}  // namespace self_righting
