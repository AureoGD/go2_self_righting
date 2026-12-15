#pragma once

#include <array>

#include "self_righting_core/robot_model.hpp"
#include "self_righting_core/types.hpp"

namespace self_righting
{

// What each leg does during a mode.
enum class LegRole
{
    FOOT,       // stands on the foot, all joints move
    PIVOT,      // rests on the shoulder (thigh frame), only the hip moves
    REFERENCE,  // free leg that follows its joint reference
    FROZEN      // free leg that stays still
};

using LegRoles = std::array<LegRole, 4>;  // in Leg order: FR, FL, RR, RL

// Joint velocities that produce a CoM velocity dr and a base angular velocity
// omega while the contacts do not move:
//
//     dq = gamma_l * dr - gamma_a * omega
struct Gamma
{
    using Matrix12x3 = Eigen::Matrix<double, 12, 3>;
    using Matrix12 = Eigen::Matrix<double, 12, 12>;

    Matrix12x3 gamma_l;
    Matrix12x3 gamma_a;

    // One block of 3 rows per leg, zero for the legs without contact:
    Matrix12x3 contact_skew;         // skew(contact - CoM)            (Sa in Python)
    Matrix12 contact_jacobian;       // Jacobian of the contact point  (Jc in Python)
    Matrix12 torque_to_force;        // pinv(contact_jacobian^T)       (Jinv in Python)
};

Eigen::Matrix3d skew(const Eigen::Vector3d & v);

// Returns false, leaving `gamma` unusable, when a contact is degenerate (for
// example a fully stretched leg). The mode must not solve its QP then.
[[nodiscard]] bool build_gamma(const RobotModel & model, const LegRoles & roles, Gamma & gamma);

}  // namespace self_righting
