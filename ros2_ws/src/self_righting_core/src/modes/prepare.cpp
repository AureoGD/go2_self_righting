#include "self_righting_core/modes/prepare.hpp"

#include <cmath>
#include <limits>

#include "self_righting_core/constraints.hpp"
#include "self_righting_core/pseudo_inverse.hpp"

namespace self_righting
{

namespace
{

constexpr double INF = std::numeric_limits<double>::infinity();

// Soft constraints: 6 distances between calves, the knee and 2 shoulder forces
constexpr int KNEE = 6;
constexpr int FRONT_FORCE = 7;
constexpr int REAR_FORCE = 8;

constexpr double LOADED = 30.0;        // N, a shoulder with more than this is on the ground
constexpr double MIN_FORCE = 30.0;     // N
constexpr double MAX_FORCE = 35.0;     // N
constexpr int FRONT_LOADED_STEPS = 5;  // steps to wait before limiting the front force

// Plane on the top of the body, in the body frame. The normal points to the belly.
constexpr double PLANE_HEIGHT = 0.06755;              // m
constexpr double PLANE_TILT = 5.0 * M_PI / 180.0;     // rad
constexpr double KNEE_CLEARANCE = 0.05;               // m

// Force of the ground on a shoulder for a leg that does not move: force = -M * torque
Eigen::Matrix3d torque_to_shoulder_force(const RobotModel & model, Leg leg)
{
    return pseudo_inverse(model.jacobian(leg, Part::THIGH).transpose()).matrix;
}

}  // namespace

Prepare::Prepare(Side side) : JointMode(9), legs_(side_legs(side))
{
    const double sign = legs_.hip_sign;
    Vector12 target;
    target.segment<3>(3 * legs_.pivot_front) << -1.05 * sign, 1.50, -2.00;
    target.segment<3>(3 * legs_.pivot_rear) << -1.05 * sign, 1.50, -2.00;
    target.segment<3>(3 * legs_.free_front) << 0.00, 1.00, -2.60;
    target.segment<3>(3 * legs_.free_rear) << -1.02 * sign, 4.15, -2.20;
    set_target(target);

    Vector12 input_weight = Vector12::Constant(100.0);
    input_weight[3 * legs_.free_rear] = 0.1;
    problem_.Q.assign(horizon_, Eigen::MatrixXd::Identity(12, 12));
    problem_.R.assign(horizon_, input_weight.asDiagonal());

    problem_.soft_max.setConstant(INF);
    problem_.soft_weight << Eigen::VectorXd::Constant(6, 1.0), 5.0, 2.0, 2.0;
}

bool Prepare::build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref)
{
    const CalfDistances calves = calf_distances(model);
    problem_.C_soft.topLeftCorner<6, 12>() = calves.jacobian;
    problem_.soft_min.head<6>() =
        (calves.jacobian * state.q - calves.distance).array() + MIN_CALF_DISTANCE;

    limit_knee(model, state);

    // Without the gravity compensation of the leg, which is not a force of the
    // ground: with it the estimate was about 10 N off, and on slopes the
    // shoulders did not reach LOADED.
    const Vector12 contact_torque = state.torque - model.gravity();
    status_.front_shoulder_force = -torque_to_shoulder_force(model, legs_.pivot_front) *
                                   contact_torque.segment<3>(3 * legs_.pivot_front);
    status_.rear_shoulder_force = -torque_to_shoulder_force(model, legs_.pivot_rear) *
                                  contact_torque.segment<3>(3 * legs_.pivot_rear);
    // The FSM leaves Prepare when this foot is loaded.
    status_.push_force = -pseudo_inverse(model.jacobian(legs_.free_rear, Part::FOOT).transpose()).matrix *
                         contact_torque.segment<3>(3 * legs_.free_rear);
    if (status_.front_shoulder_force.norm() > LOADED)
    {
        ++front_loaded_steps_;
    }
    limit_shoulder_force(
        FRONT_FORCE, model, legs_.pivot_front, front_loaded_steps_ > FRONT_LOADED_STEPS);
    limit_shoulder_force(
        REAR_FORCE, model, legs_.pivot_rear, status_.rear_shoulder_force.norm() > LOADED);

    return JointMode::build(model, state, q_ref);
}

void Prepare::limit_knee(const RobotModel & model, const RobotState & state)
{
    const Eigen::Matrix3d rotation = model.base_rotation();
    const Eigen::Vector3d normal =
        rotation * Eigen::Vector3d(std::sin(PLANE_TILT), 0.0, -std::cos(PLANE_TILT));
    const Eigen::Vector3d plane =
        state.base_position + rotation * Eigen::Vector3d(0.0, 0.0, PLANE_HEIGHT);

    // distance + gradient (q_next - q) >= KNEE_CLEARANCE
    const int joint = 3 * legs_.free_rear;
    const double distance = normal.dot(model.position(legs_.free_rear, Part::CALF) - plane);
    const Eigen::RowVector3d gradient =
        normal.transpose() * model.jacobian(legs_.free_rear, Part::CALF);
    problem_.C_soft.block<1, 3>(KNEE, joint) = gradient;
    problem_.soft_min[KNEE] = KNEE_CLEARANCE - distance + gradient * state.q.segment<3>(joint);
}

void Prepare::limit_shoulder_force(int row, const RobotModel & model, Leg leg, bool active)
{
    problem_.C_soft.row(row).setZero();
    problem_.soft_min[row] = -INF;
    problem_.soft_max[row] = INF;
    if (!active)
    {
        return;
    }

    // The leg is held by the ground, so its torque is kp (q_ref - q).
    const Eigen::RowVector3d force_per_radian =
        -torque_to_shoulder_force(model, leg).row(2) * kp_.segment<3>(3 * leg).asDiagonal();
    problem_.C_soft.block<1, 3>(row, 3 * leg) = -force_per_radian;
    problem_.C_soft.block<1, 3>(row, 12 + 3 * leg) = force_per_radian;
    problem_.soft_min[row] = MIN_FORCE;
    problem_.soft_max[row] = MAX_FORCE;
}

}  // namespace self_righting
