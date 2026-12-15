#include "self_righting_core/modes/roll.hpp"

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

// Hard constraints: q_ref, torque, and the CoM and the CP inside the 5 contacts
constexpr int TORQUE = 12;
constexpr int COM_AND_CP = 24;
constexpr int HARD = 34;

// Soft constraints: friction and normal force of the foot, normal force of both
// shoulders, and the CP past the shoulders
constexpr int FOOT_FORCE = 0;
constexpr int FRONT_SHOULDER_FORCE = 5;
constexpr int REAR_SHOULDER_FORCE = 6;
constexpr int CP_CROSSING = 7;
constexpr int SOFT = 8;

LegRoles roles(const SideLegs & legs)
{
    LegRoles roles;
    roles[legs.pivot_front] = LegRole::PIVOT;
    roles[legs.pivot_rear] = LegRole::PIVOT;
    roles[legs.free_front] = LegRole::FROZEN;
    roles[legs.free_rear] = LegRole::FOOT;
    return roles;
}

}  // namespace

Roll::Roll(Side side)
: BodyMode(HORIZON, BODY_STATES, HARD, SOFT, roles(side_legs(side))),
  legs_(side_legs(side)),
  capture_point_(side)
{
    kd_.segment<3>(3 * legs_.free_front).setConstant(0.3);

    // Outputs: orientation and joints of the free rear leg
    problem_.Cy.setZero(7, states_ + 12);
    problem_.Cy.block<4, 4>(0, ORIENTATION).setIdentity();
    problem_.Cy.block<3, 3>(4, JOINTS + 3 * legs_.free_rear).setIdentity();
    problem_.ref.setZero(HORIZON, 7);
    problem_.ref.rightCols<3>().rowwise() = Eigen::RowVector3d(0.8 * legs_.hip_sign, 4.0, -1.8);

    Eigen::VectorXd output_weight(7);
    output_weight << 5.0, 5.0, 5.0, 5.0, 2.5, 2.5, 2.5;
    Vector12 input_weight;
    input_weight.segment<3>(3 * legs_.pivot_front) << 10.0, 100.0, 100.0;
    input_weight.segment<3>(3 * legs_.pivot_rear) << 10.0, 100.0, 100.0;
    input_weight.segment<3>(3 * legs_.free_front).setConstant(1.0);
    input_weight.segment<3>(3 * legs_.free_rear).setConstant(0.1);
    problem_.Q.assign(HORIZON, output_weight.asDiagonal());
    problem_.R.assign(HORIZON, input_weight.asDiagonal());

    problem_.C_hard.topRightCorner<12, 12>().setIdentity();

    problem_.soft_min << -INF, -INF, 0.0, 0.0, 5.0, 30.0, 15.0, 0.0;
    problem_.soft_max << 0.0, 0.0, INF, INF, 200.0, 150.0, 150.0, INF;
    problem_.soft_weight << 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 20.0;
}

bool Roll::build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref)
{
    const Eigen::Vector3d front_shoulder = model.position(legs_.pivot_front, Part::THIGH);
    const Eigen::Vector3d rear_shoulder = model.position(legs_.pivot_rear, Part::THIGH);
    const Eigen::Vector3d foot = model.position(legs_.free_rear, Part::FOOT);

    HalfPlanes polygon;
    if (!update_body(model, state, q_ref) ||
        !capture_point_.update(front_shoulder, rear_shoulder, model.com(), model.com_velocity()) ||
        !support_polygon(
            {rear_shoulder, model.position(legs_.pivot_rear, Part::FOOT),
             model.position(legs_.pivot_front, Part::FOOT), front_shoulder, foot},
            polygon))
    {
        return false;
    }
    set_dynamics(Ac_, Bc_);
    status_.cp_crossed = capture_point_.cp_crossed();
    status_.com_crossed = capture_point_.com_crossed();

    problem_.ref.leftCols<4>().rowwise() =
        orientation_reference(state.orientation).coeffs().transpose();

    // Hard constraints
    const Eigen::MatrixXd torque = torque_matrix();
    problem_.C_hard.middleRows<12>(TORQUE) = torque;
    problem_.hard_min.head<COM_AND_CP>() << model.q_min(), -model.torque_max();
    problem_.hard_max.head<COM_AND_CP>() << model.q_max(), model.torque_max();
    limit_com_and_cp(COM_AND_CP, polygon, capture_point_.omega_0());

    // Soft constraints
    const Eigen::MatrixXd force = -gamma_.torque_to_force * torque;  // 3 rows per leg
    const ContactFrame ground = contact_frames({foot, front_shoulder, rear_shoulder})[0];
    problem_.C_soft.middleRows<5>(FOOT_FORCE) =
        friction_pyramid(ground, FRICTION) * force.middleRows<3>(3 * legs_.free_rear);
    problem_.C_soft.row(FRONT_SHOULDER_FORCE) =
        ground.normal.transpose() * force.middleRows<3>(3 * legs_.pivot_front);
    problem_.C_soft.row(REAR_SHOULDER_FORCE) =
        ground.normal.transpose() * force.middleRows<3>(3 * legs_.pivot_rear);

    const Eigen::RowVector3d normal = capture_point_.normal().transpose();
    problem_.C_soft.block<1, 3>(CP_CROSSING, COM) = normal;
    problem_.C_soft.block<1, 3>(CP_CROSSING, COM_VELOCITY) = normal / capture_point_.omega_0();
    problem_.soft_min[CP_CROSSING] = capture_point_.lower_bound();
    return true;
}

}  // namespace self_righting
