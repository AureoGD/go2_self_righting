#include "self_righting_core/gamma_builder.hpp"

#include "self_righting_core/pseudo_inverse.hpp"

namespace self_righting
{

Eigen::Matrix3d skew(const Eigen::Vector3d & v)
{
    Eigen::Matrix3d m;
    m << 0.0, -v.z(), v.y(),
        v.z(), 0.0, -v.x(),
        -v.y(), v.x(), 0.0;
    return m;
}

bool build_gamma(const RobotModel & model, const LegRoles & roles, Gamma & gamma)
{
    const Matrix3x12 com_jacobian = model.com_jacobian();

    // system * dq = dr_selector * dr - contact_skew * omega, 3 rows per leg
    Gamma::Matrix12 system = Gamma::Matrix12::Zero();
    Gamma::Matrix12x3 dr_selector = Gamma::Matrix12x3::Zero();
    gamma.contact_skew.setZero();
    gamma.contact_jacobian.setZero();

    for (const Leg leg : LEGS)
    {
        const int i = 3 * leg;

        if (roles[leg] == LegRole::FOOT || roles[leg] == LegRole::PIVOT)
        {
            // (J_com - J_contact) dq = dr - skew(contact - CoM) omega
            const Part contact = roles[leg] == LegRole::FOOT ? Part::FOOT : Part::THIGH;
            const Eigen::Matrix3d jacobian = model.jacobian(leg, contact);

            system.middleRows<3>(i) = com_jacobian;
            system.block<3, 3>(i, i) -= jacobian;
            dr_selector.middleRows<3>(i).setIdentity();
            gamma.contact_skew.middleRows<3>(i) = skew(model.position(leg, contact) - model.com());
            gamma.contact_jacobian.block<3, 3>(i, i) = jacobian;
        }
        else
        {
            // dq_leg = 0. The motion that a REFERENCE leg gets from its joint
            // reference is added by the mode itself.
            system.block<3, 3>(i, i).setIdentity();
        }
    }

    // Remove the joints that do not move. The columns of a REFERENCE leg stay,
    // because its motion also moves the CoM.
    int moving_joints = 12;
    for (const Leg leg : LEGS)
    {
        if (roles[leg] == LegRole::PIVOT)
        {
            system.middleCols<2>(3 * leg + 1).setZero();
            moving_joints -= 2;
        }
        else if (roles[leg] == LegRole::FROZEN)
        {
            system.middleCols<3>(3 * leg).setZero();
            moving_joints -= 3;
        }
    }

    const PseudoInverse inverse = pseudo_inverse(system, 1e-6);
    if (inverse.rank != moving_joints)
    {
        return false;
    }

    gamma.gamma_l = inverse.matrix * dr_selector;
    gamma.gamma_a = inverse.matrix * gamma.contact_skew;
    gamma.torque_to_force = pseudo_inverse(gamma.contact_jacobian.transpose()).matrix;
    return true;
}

}  // namespace self_righting
