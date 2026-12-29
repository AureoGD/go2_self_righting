#include "self_righting_core/modes/stand_up.hpp"

#include <cmath>
#include <limits>

#include "self_righting_core/references.hpp"

namespace self_righting
{

namespace
{

constexpr double INF = std::numeric_limits<double>::infinity();
constexpr int HORIZON = 20;
const double FRICTION = 0.8 / std::sqrt(2.0);
constexpr double COM_HEIGHT = 0.18;  // m, above the feet
// N, normal force of each foot. On a slope the uphill feet carry little: with
// 30 N the MPC had no solution from about 15 degrees.
constexpr double MIN_FORCE = 5.0;
constexpr double MAX_FORCE = 150.0;
// Orientation error. With 1, as in the first version, the torso stayed tilted
// by about the slope angle. With 100 the robot levelled too hard on 20 degree
// slopes and lifted its rear feet.
constexpr double TILT_WEIGHT = 30.0;
// m, of the CoM, to switch the torso target from the feet plane to level. On
// the rise alone: with the estimated contact flags, waiting for the four feet
// often kept the torso parallel to the slope.
constexpr double LEVEL_RISE = 0.05;
constexpr double YAW_WEIGHT = 1.0;

// Hard constraints: q_ref, the CoM and the CP inside the hexagon, and the
// friction and normal force of each foot
constexpr int COM_AND_CP = 12;
constexpr int FORCE = 24;
constexpr int HARD = 44;

}  // namespace

StandUp::StandUp()
: BodyMode(
      HORIZON, BODY_STATES, HARD, 0,
      {LegRole::FOOT, LegRole::FOOT, LegRole::FOOT, LegRole::FOOT})
{
    // Outputs: CoM position, orientation error, CoM velocity and angular
    // velocity. The orientation error is the vector part of q_ref* (x) q, half
    // the rotation from the reference in its own frame: x and y tilt, z yaw.
    // Its rows of Cy change with the reference, in build().
    problem_.Cy.setZero(12, states_ + 12);
    problem_.Cy.block<3, 3>(0, COM).setIdentity();
    problem_.Cy.block<3, 3>(6, COM_VELOCITY).setIdentity();
    problem_.Cy.block<3, 3>(9, ANGULAR_VELOCITY).setIdentity();
    problem_.ref.setZero(HORIZON, 12);

    Eigen::VectorXd output_weight(12);
    output_weight << 1.0, 1.0, 100.0, TILT_WEIGHT, TILT_WEIGHT, YAW_WEIGHT,
        0.5, 0.5, 0.5, 0.5, 0.5, 0.5;
    problem_.Q.assign(HORIZON, output_weight.asDiagonal());
    output_weight.head<3>() << 0.1, 0.1, 10.0;
    problem_.Q.back() = output_weight.asDiagonal();
    problem_.R.assign(HORIZON, 10.0 * Eigen::MatrixXd::Identity(12, 12));
    problem_.R.back() *= 10.0;

    problem_.C_hard.topRightCorner<12, 12>().setIdentity();
    for (const Leg leg : LEGS)
    {
        problem_.hard_min.segment<5>(FORCE + 5 * leg) << -INF, -INF, 0.0, 0.0, MIN_FORCE;
        problem_.hard_max.segment<5>(FORCE + 5 * leg) << 0.0, 0.0, INF, INF, MAX_FORCE;
    }
}

bool StandUp::build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref)
{
    Points feet;
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    for (const Leg leg : LEGS)
    {
        feet.push_back(model.position(leg, Part::FOOT));
        center += feet.back() / 4.0;
    }

    HalfPlanes hexagon;
    if (!update_body(model, state, q_ref) || !support_hexagon(feet, hexagon))
    {
        return false;
    }
    set_dynamics(Ac_, Bc_);

    // References
    if (!started_)  // keeps the height reference of the first step
    {
        started_ = true;
        problem_.ref.col(2).setConstant(center.z() + COM_HEIGHT);
        start_com_z_ = model.com().z();
    }
    level_ = level_ || model.com().z() - start_com_z_ > LEVEL_RISE;
    const Eigen::Vector3d normal = level_ ? Eigen::Vector3d::UnitZ() : plane_normal(feet);
    problem_.ref.leftCols<2>().rowwise() = center.head<2>().transpose();
    // Orientation error: vector part of q_ref* (x) q = L q, reference 0
    const Eigen::Quaterniond p = orientation_reference(state.orientation, normal).conjugate();
    problem_.Cy.block<3, 4>(3, ORIENTATION) <<  // columns x, y, z, w of q
        p.w(), -p.z(), p.y(), p.x(),
        p.z(), p.w(), -p.x(), p.y(),
        -p.y(), p.x(), p.w(), p.z();

    // Hard constraints
    problem_.hard_min.head<12>() = model.q_min();
    problem_.hard_max.head<12>() = model.q_max();
    limit_com_and_cp(COM_AND_CP, hexagon, pendulum_frequency(feet, model.com()));

    const Eigen::MatrixXd force = -gamma_.torque_to_force * torque_matrix();  // 3 rows per leg
    const std::vector<ContactFrame> frames = contact_frames(feet, model.base_rotation().col(0));
    for (const Leg leg : LEGS)
    {
        problem_.C_hard.middleRows<5>(FORCE + 5 * leg) =
            friction_pyramid(frames[leg], FRICTION) * force.middleRows<3>(3 * leg);
    }
    return true;
}

}  // namespace self_righting
