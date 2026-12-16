#include "self_righting_core/modes/settle.hpp"

#include <cmath>
#include <limits>

#include "self_righting_core/references.hpp"

namespace self_righting
{

namespace
{

constexpr double INF = std::numeric_limits<double>::infinity();
constexpr int HORIZON = 15;
const double FRICTION = 0.8 / std::sqrt(2.0);
constexpr double MIN_FORCE = 30.0;  // N, normal to the ground
constexpr double MAX_FORCE = 75.0;  // N

// Hard constraints: q_ref, and the CoM and the CP inside the 4 contacts
constexpr int COM_AND_CP = 12;
constexpr int HARD = 20;

// Soft constraints: friction and normal force of each contact
constexpr int SOFT = 20;

LegRoles roles(const SideLegs & legs)
{
    LegRoles roles;
    roles[legs.pivot_front] = LegRole::PIVOT;
    roles[legs.pivot_rear] = LegRole::PIVOT;
    roles[legs.free_front] = LegRole::FOOT;
    roles[legs.free_rear] = LegRole::FOOT;
    return roles;
}

}  // namespace

Settle::Settle(Side side)
: BodyMode(HORIZON, BODY_STATES, HARD, SOFT, roles(side_legs(side))), legs_(side_legs(side))
{
    const int front = 3 * legs_.pivot_front;
    const int rear = 3 * legs_.pivot_rear;

    // The pivot legs lie on the shoulder, so their thigh and calf move freely.
    const double speed = kp_[0] / (kd_[0] + JOINT_DAMPING);
    free_joint_speed_.segment<2>(front + 1).setConstant(speed);
    free_joint_speed_.segment<2>(rear + 1).setConstant(speed);

    // Outputs: CoM height, orientation, thighs and calves of the pivot legs
    problem_.Cy.setZero(9, states_ + 12);
    problem_.Cy(0, COM + 2) = 1.0;
    problem_.Cy.block<4, 4>(1, ORIENTATION).setIdentity();
    problem_.Cy(5, JOINTS + front + 1) = 1.0;
    problem_.Cy(6, JOINTS + rear + 1) = 1.0;
    problem_.Cy(7, JOINTS + rear + 2) = 1.0;
    problem_.Cy(8, JOINTS + front + 2) = 1.0;
    problem_.ref.setZero(HORIZON, 9);
    problem_.ref.rightCols<4>().rowwise() = Eigen::RowVector4d(2.6, 2.6, -2.6, -2.6);

    Eigen::VectorXd output_weight(9);
    output_weight << 0.01, 0.01, 0.01, 0.01, 0.01, 2.5, 2.5, 2.5, 2.5;
    Vector12 input_weight = Vector12::Constant(5.0);
    input_weight.segment<3>(front) << 5.0, 250.0, 250.0;
    input_weight.segment<3>(rear) << 5.0, 250.0, 250.0;
    problem_.Q.assign(HORIZON, output_weight.asDiagonal());
    problem_.R.assign(HORIZON, input_weight.asDiagonal());
    problem_.R.back() *= 10.0;

    problem_.C_hard.topRightCorner<12, 12>().setIdentity();

    for (const Leg leg : LEGS)
    {
        auto min = problem_.soft_min.segment<5>(5 * leg);
        auto max = problem_.soft_max.segment<5>(5 * leg);
        auto weight = problem_.soft_weight.segment<5>(5 * leg);
        if (roles_[leg] == LegRole::FOOT)
        {
            min << -INF, -INF, 0.0, 0.0, MIN_FORCE;
            max << 0.0, 0.0, INF, INF, MAX_FORCE;
            weight.setConstant(2.5);
        }
        else  // only the normal force of the shoulders is limited
        {
            min << -INF, -INF, -INF, -INF, MIN_FORCE;
            max << INF, INF, INF, INF, MAX_FORCE;
            weight.setConstant(0.005);
        }
    }
}

bool Settle::build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref)
{
    Points contacts;
    for (const Leg leg : LEGS)
    {
        contacts.push_back(
            model.position(leg, roles_[leg] == LegRole::FOOT ? Part::FOOT : Part::THIGH));
    }

    HalfPlanes polygon;
    if (!update_body(model, state, q_ref) || !support_polygon(contacts, polygon))
    {
        return false;
    }
    set_dynamics(Ac_, Bc_);

    status_.plane_normal = plane_normal(contacts);
    problem_.ref.middleCols<4>(1).rowwise() =
        orientation_reference(state.orientation, status_.plane_normal).coeffs().transpose();

    // Hard constraints
    problem_.hard_min.head<12>() = model.q_min();
    problem_.hard_max.head<12>() = model.q_max();
    limit_com_and_cp(COM_AND_CP, polygon, pendulum_frequency(contacts, model.com()));

    // Soft constraints
    const Eigen::MatrixXd force = -gamma_.torque_to_force * torque_matrix();  // 3 rows per leg
    const std::vector<ContactFrame> frames = contact_frames(contacts);
    for (const Leg leg : LEGS)
    {
        problem_.C_soft.middleRows<5>(5 * leg) =
            friction_pyramid(frames[leg], FRICTION) * force.middleRows<3>(3 * leg);
    }
    return true;
}

}  // namespace self_righting
