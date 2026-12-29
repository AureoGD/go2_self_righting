#include "self_righting_fsm/self_righting_fsm.hpp"

#include <cmath>

#include "self_righting_core/constraints.hpp"

namespace self_righting
{

namespace
{

constexpr double SAFE_TOLERANCE = 0.15;     // rad
constexpr double PRONE_TOLERANCE = 0.20;    // rad

// Prepare ends when the free rear foot pushes on the ground. The force estimate
// is static, so it counts only while that leg does not move, and the body must
// be at rest. The shoulder forces are not used: on slopes their contact force
// passes almost through the hip axis and the torques cannot see it.
constexpr double PUSH_LOAD = 15.0;        // N
constexpr int PUSH_LOAD_STEPS = 5;        // with more load than PUSH_LOAD
constexpr double LEG_STILL_SPEED = 0.2;   // rad/s, of every joint of the push leg
constexpr double REST_SPEED = 0.05;       // m/s, of the base
constexpr double REST_ROTATION = 0.1;     // rad/s, of the base

constexpr int PUSH_STEPS = 5;  // with the foot on the ground

// A foot has landed if it touches the ground, if it is very close to its
// target, or if it has been close to it for some steps.
constexpr double FOOT_VERY_CLOSE = 0.005;  // m
constexpr double FOOT_CLOSE = 0.03;        // m
constexpr int FOOT_STEPS = 10;

constexpr double STAND_RISE = 0.07;   // m, of the CoM
// Python uses 0.01, but the estimated velocity can have more noise than that.
constexpr double STAND_SPEED = 0.03;  // m/s

// The same 3 joints in the four legs, with the sign of each hip
Vector12 all_legs(double hip_right, double hip_left, double thigh, double calf)
{
    Vector12 q;
    q << hip_right, thigh, calf, hip_left, thigh, calf, hip_right, thigh, calf, hip_left, thigh, calf;
    return q;
}

const Vector12 SAFE_POSITION = all_legs(0.7, -0.7, 1.4, -2.6);
const Vector12 PRONE_POSITION = all_legs(0.0, 0.0, 1.4, -2.7);

template <typename A, typename B>
bool close(const A & q, const B & target, double tolerance)
{
    return ((q - target).cwiseAbs().array() < tolerance).all();
}

bool is_upside_down(const RobotState & state)
{
    return state.orientation.toRotationMatrix()(2, 2) < -0.1;
}

Side leaning_side(const RobotState & state)
{
    const Eigen::Matrix3d rotation = state.orientation.toRotationMatrix();
    const double gravity_y = -rotation(2, 1);  // in the body frame, between -1 and 1
    if (std::abs(gravity_y) < 0.01)            // flat on its back: both are equal
    {
        const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
        return yaw >= 0.0 ? Side::CW : Side::CCW;
    }
    return gravity_y < -0.02 ? Side::CW : Side::CCW;
}

bool com_inside_feet(const RobotModel & model)
{
    Points feet;
    for (const Leg leg : LEGS)
    {
        feet.push_back(model.position(leg, Part::FOOT));
    }
    HalfPlanes polygon;
    return support_polygon(feet, polygon) &&
           ((polygon.A * model.com().head<2>()).array() < polygon.b.array()).all();
}

}  // namespace

ModeId SelfRightingFsm::update(
    const RobotState & state, const RobotModel & model, const ModeStatus & status)
{
    const ModeId next = next_mode(state, model, status);
    if (next != mode_)
    {
        front_count_ = 0;
        rear_count_ = 0;
        mode_ = next;
    }
    return mode_;
}

void SelfRightingFsm::reset()
{
    *this = SelfRightingFsm(side_);
}

ModeId SelfRightingFsm::next_mode(
    const RobotState & state, const RobotModel & model, const ModeStatus & status)
{
    switch (mode_)
    {
        case ModeId::HOLD:
            return is_upside_down(state) ? ModeId::GO_SAFE : mode_;

        case ModeId::GO_SAFE:
            if (close(state.q, SAFE_POSITION, SAFE_TOLERANCE))
            {
                const Side side = side_.value_or(leaning_side(state));
                return side == Side::CW ? ModeId::PREPARE_CW : ModeId::PREPARE_CCW;
            }
            return mode_;

        case ModeId::PREPARE_CW:
            return prepared(state, status, Side::CW) ? ModeId::ROLL_CW : mode_;
        case ModeId::PREPARE_CCW:
            return prepared(state, status, Side::CCW) ? ModeId::ROLL_CCW : mode_;

        case ModeId::ROLL_CW:
            return pushed(state, Side::CW) ? ModeId::SWING_CW : mode_;
        case ModeId::ROLL_CCW:
            return pushed(state, Side::CCW) ? ModeId::SWING_CCW : mode_;

        case ModeId::SWING_CW:
            return feet_landed(state, status, Side::CW) ? ModeId::SETTLE_CW : mode_;
        case ModeId::SWING_CCW:
            return feet_landed(state, status, Side::CCW) ? ModeId::SETTLE_CCW : mode_;

        case ModeId::SETTLE_CW:
            return com_inside_feet(model) ? ModeId::PRONE_CW : mode_;
        case ModeId::SETTLE_CCW:
            return com_inside_feet(model) ? ModeId::PRONE_CCW : mode_;

        case ModeId::PRONE_CW:
        case ModeId::PRONE_CCW:
            if (status.prone_finished && close(state.q, PRONE_POSITION, PRONE_TOLERANCE))
            {
                prone_height_ = model.com().z();
                return ModeId::STAND_UP;
            }
            return mode_;

        case ModeId::STAND_UP:
            finished_ = finished_ || standing(model);
            return mode_;
    }
    return mode_;
}

bool SelfRightingFsm::prepared(const RobotState & state, const ModeStatus & status, Side side)
{
    const int push_leg = side_legs(side).free_rear;
    const bool leg_still = state.dq.segment<3>(3 * push_leg).cwiseAbs().maxCoeff() < LEG_STILL_SPEED;
    if (status.push_force.norm() > PUSH_LOAD && leg_still)
    {
        ++front_count_;
    }
    const bool rest = state.base_velocity.norm() < REST_SPEED && state.angular_velocity.norm() < REST_ROTATION;
    return front_count_ > PUSH_LOAD_STEPS && rest && leg_still;
}

bool SelfRightingFsm::pushed(const RobotState & state, Side side)
{
    // The roll ends when the rear foot that pushes leaves the ground. At the
    // start it may not be on the ground yet. Python does not check that, and
    // then the roll can end before the push.
    if (state.foot_contact[side_legs(side).free_rear])
    {
        ++rear_count_;
        return false;
    }
    return rear_count_ >= PUSH_STEPS;
}

bool SelfRightingFsm::feet_landed(const RobotState & state, const ModeStatus & status, Side side)
{
    const auto landed = [](bool contact, double distance, int & count) {
        if (distance < FOOT_CLOSE)
        {
            ++count;
        }
        return contact || distance < FOOT_VERY_CLOSE ||
               (distance < FOOT_CLOSE && count > FOOT_STEPS);
    };

    const SideLegs legs = side_legs(side);
    const bool front = landed(
        state.foot_contact[legs.free_front], status.front_foot_error.norm(), front_count_);
    const bool rear =
        landed(state.foot_contact[legs.free_rear], status.rear_foot_error.norm(), rear_count_);
    return front && rear;
}

bool SelfRightingFsm::standing(const RobotModel & model) const
{
    return model.com().z() - prone_height_ > STAND_RISE && model.com_velocity().norm() < STAND_SPEED;
}

}  // namespace self_righting
