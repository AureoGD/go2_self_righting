#include "self_righting_core/modes/swing.hpp"

#include <limits>

#include "self_righting_core/references.hpp"

namespace self_righting
{

namespace
{

constexpr double INF = std::numeric_limits<double>::infinity();
constexpr int HORIZON = 20;

// Hard constraints: q_ref and torque
constexpr int TORQUE = 12;
constexpr int HARD = 24;

// Soft constraints: the CP past the shoulders, and the CoM and the CP inside
// the 4 contacts of the pivot legs
constexpr int CP_CROSSING = 0;
constexpr int COM_INSIDE = 1;
constexpr int CP_INSIDE = 5;
constexpr int SOFT = 9;

// Free legs: kd 2.0 (0.3 before), tested on slopes up to 20 degrees
constexpr double FREE_LEG_KD = 2.0;
constexpr double CP_MARGIN = 0.01;      // m
constexpr double CROSSED_WEIGHT = 0.3;  // of the CoM and CP rows once the CoM has crossed

LegRoles roles(const SideLegs & legs)
{
    LegRoles roles;
    roles[legs.pivot_front] = LegRole::PIVOT;
    roles[legs.pivot_rear] = LegRole::PIVOT;
    roles[legs.free_front] = LegRole::REFERENCE;
    roles[legs.free_rear] = LegRole::REFERENCE;
    return roles;
}

}  // namespace

// The state has also the position of the two free feet.
Swing::Swing(Side side)
: BodyMode(HORIZON, BODY_STATES + 6, HARD, SOFT, roles(side_legs(side))),
  legs_(side_legs(side)),
  capture_point_(side),
  planner_(HORIZON, CONTROL_PERIOD)
{
    for (const Leg leg : {legs_.free_front, legs_.free_rear})
    {
        kd_.segment<3>(3 * leg).setConstant(FREE_LEG_KD);
        free_joint_speed_.segment<3>(3 * leg).setConstant(kp_[3 * leg] / (FREE_LEG_KD + JOINT_DAMPING));
    }

    // Outputs: orientation, hips of the pivot legs and free feet
    problem_.Cy.setZero(12, states_ + 12);
    problem_.Cy.block<4, 4>(0, ORIENTATION).setIdentity();
    problem_.Cy(4, JOINTS + 3 * legs_.pivot_front) = 1.0;
    problem_.Cy(5, JOINTS + 3 * legs_.pivot_rear) = 1.0;
    problem_.Cy.block<6, 6>(6, BODY_STATES).setIdentity();
    problem_.ref.setZero(HORIZON, 12);
    problem_.ref.middleCols<2>(4).setConstant(0.6 * legs_.hip_sign);

    Vector12 output_weight;
    output_weight << 0.05, 0.05, 0.05, 0.05, 0.5, 0.5, 1.5, 1.5, 1.5, 1.5, 1.5, 1.5;
    Vector12 input_weight = Vector12::Constant(5.0);
    input_weight.segment<3>(3 * legs_.pivot_front) << 25.0, 250.0, 250.0;
    input_weight.segment<3>(3 * legs_.pivot_rear) << 25.0, 250.0, 250.0;
    problem_.Q.assign(HORIZON, output_weight.asDiagonal());
    problem_.R.assign(HORIZON, input_weight.asDiagonal());

    problem_.C_hard.topRightCorner<12, 12>().setIdentity();

    problem_.soft_min.setConstant(-INF);
    problem_.soft_max.setConstant(INF);
    problem_.soft_weight[CP_CROSSING] = 10.0;
}

bool Swing::build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref)
{
    const Points contacts = {
        model.position(legs_.pivot_front, Part::FOOT),
        model.position(legs_.pivot_front, Part::THIGH),
        model.position(legs_.pivot_rear, Part::THIGH),
        model.position(legs_.pivot_rear, Part::FOOT)};
    const Eigen::Vector3d front_foot = model.position(legs_.free_front, Part::FOOT);
    const Eigen::Vector3d rear_foot = model.position(legs_.free_rear, Part::FOOT);

    HalfPlanes polygon;
    if (!update_body(model, state, q_ref) ||
        !capture_point_.update(contacts[1], contacts[2], model.com(), model.com_velocity()) ||
        !support_polygon(contacts, polygon))
    {
        return false;
    }

    add_foot(BODY_STATES, model, legs_.free_front, legs_.pivot_front);
    add_foot(BODY_STATES + 3, model, legs_.free_rear, legs_.pivot_rear);
    set_dynamics(Ac_, Bc_);
    problem_.s0.segment<6>(BODY_STATES) << front_foot, rear_foot;

    // References
    if (!started_)  // keeps the orientation reference of the first step
    {
        started_ = true;
        problem_.ref.leftCols<4>().rowwise() =
            orientation_reference(state.orientation).coeffs().transpose();
    }
    planner_.update(contacts, front_foot, rear_foot);
    problem_.ref.middleCols<3>(6) = planner_.front_reference();
    problem_.ref.middleCols<3>(9) = planner_.rear_reference();
    status_.front_foot_error = planner_.front_error();
    status_.rear_foot_error = planner_.rear_error();

    // Hard constraints
    problem_.C_hard.middleRows<12>(TORQUE) = torque_matrix();
    problem_.hard_min << model.q_min(), -model.torque_max();
    problem_.hard_max << model.q_max(), model.torque_max();

    // The CoM and the CP inside the support the robot will have once the free
    // feet land: the pivot feet and the landing points of the free feet. The CP
    // with a margin.
    const Points landing = {contacts[0], planner_.front_end(), planner_.rear_end(), contacts[3]};
    if (!support_polygon(landing, polygon))
    {
        return false;
    }

    // Soft constraints
    const double omega_0 = capture_point_.omega_0();
    const Eigen::RowVector3d normal = capture_point_.normal().transpose();
    problem_.C_soft.block<1, 3>(CP_CROSSING, COM) = normal;
    problem_.C_soft.block<1, 3>(CP_CROSSING, COM_VELOCITY) = normal / omega_0;
    problem_.soft_min[CP_CROSSING] = capture_point_.lower_bound();

    problem_.C_soft.block<4, 2>(COM_INSIDE, COM) = polygon.A;
    problem_.C_soft.block<4, 2>(CP_INSIDE, COM) = polygon.A;
    problem_.C_soft.block<4, 2>(CP_INSIDE, COM_VELOCITY) = polygon.A / omega_0;
    problem_.soft_max.tail<8>() << polygon.b, polygon.b;
    problem_.soft_max.tail<4>() -= CP_MARGIN * polygon.A.rowwise().norm();

    // Once the CoM has crossed, it must not leave the support. With 10 instead of
    // CROSSED_WEIGHT the robot stopped rolling and fell back on slopes.
    problem_.soft_weight.tail<8>().setConstant(capture_point_.com_crossed() ? CROSSED_WEIGHT : 0.1);
    return true;
}

void Swing::add_foot(int row, const RobotModel & model, Leg free_leg, Leg pivot_leg)
{
    // The foot moves with the body, which turns around the shoulder on the
    // ground, and with its own joints: speed * (q_ref - q).
    const int pivot = 3 * pivot_leg;
    const int free = 3 * free_leg;
    const Eigen::Matrix3d shoulder_jacobian = model.jacobian(pivot_leg, Part::THIGH);
    const Eigen::Vector3d arm =
        model.position(free_leg, Part::FOOT) - model.position(pivot_leg, Part::THIGH);
    const Eigen::Matrix3d foot_per_radian =
        model.jacobian(free_leg, Part::FOOT) * free_joint_speed_.segment<3>(free).asDiagonal();

    Ac_.block<3, 3>(row, COM_VELOCITY) = -shoulder_jacobian * gamma_.gamma_l.middleRows<3>(pivot);
    Ac_.block<3, 3>(row, ANGULAR_VELOCITY) =
        -skew(arm) + shoulder_jacobian * gamma_.gamma_a.middleRows<3>(pivot);
    Ac_.block<3, 3>(row, JOINTS + free) = -foot_per_radian;
    Bc_.block<3, 3>(row, free) = foot_per_radian;
}

}  // namespace self_righting
