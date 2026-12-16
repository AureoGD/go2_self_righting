#include "self_righting_core/modes/go_safe.hpp"

#include <limits>

#include "self_righting_core/constraints.hpp"

namespace self_righting
{

GoSafe::GoSafe() : JointMode(6)
{
    Vector12 target;
    target << 0.7, 1.4, -2.6, -0.7, 1.4, -2.6, 0.7, 1.4, -2.6, -0.7, 1.4, -2.6;
    set_target(target);

    problem_.Q.assign(horizon_, Eigen::MatrixXd::Identity(12, 12));
    problem_.R.assign(horizon_, 150.0 * Eigen::MatrixXd::Identity(12, 12));

    problem_.soft_max.setConstant(std::numeric_limits<double>::infinity());
    problem_.soft_weight.setConstant(1.0);
}

bool GoSafe::build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref)
{
    const CalfDistances calves = calf_distances(model);
    problem_.C_soft.leftCols<12>() = calves.jacobian;
    problem_.soft_min =
        (calves.jacobian * state.q - calves.distance).array() + MIN_CALF_DISTANCE;

    return JointMode::build(model, state, q_ref);
}

}  // namespace self_righting
