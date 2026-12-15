#pragma once

#include <memory>
#include <optional>
#include <string>

#include "self_righting_core/mode.hpp"

namespace self_righting
{

// Same numbers as in the Python controller
enum class ModeId
{
    HOLD = 0,
    GO_SAFE = 1,
    PREPARE_CW = 2,
    ROLL_CW = 3,
    SWING_CW = 4,
    SETTLE_CW = 5,
    PRONE_CW = 6,
    STAND_UP = 7,
    PREPARE_CCW = 8,
    ROLL_CCW = 9,
    SWING_CCW = 10,
    SETTLE_CCW = 11,
    PRONE_CCW = 12
};

// Reference of the joint PD: torque = kp (q_ref - q) - kd dq + gravity
struct JointCommand
{
    Vector12 q_ref;
    Vector12 kp;
    Vector12 kd;
};

// The self-righting controller: runs the mode that the FSM asks for and keeps
// the joint reference. This is the class that the robot interface uses.
class Scheduler
{
public:
    explicit Scheduler(const std::string & urdf_path) : model_(urdf_path) {}

    // Call once per control step (CONTROL_PERIOD). When the mode changes, the
    // new one starts without any memory.
    //
    // The change of q_ref calculated in this call is applied in the next one, as
    // in the Python controller.
    JointCommand step(const RobotState & state, ModeId mode);

    // Starts again in HOLD from this joint reference. Without it, the first
    // reference is the measured joint position.
    void reset(const Vector12 & q_ref);

    ModeId mode_id() const { return mode_id_; }
    const ModeStatus & status() const { return mode_ ? mode_->status() : hold_status_; }

    // Updated with the state of the last step
    const RobotModel & model() const { return model_; }

private:
    RobotModel model_;

    ModeId mode_id_{ModeId::HOLD};
    std::unique_ptr<Mode> mode_;  // empty in HOLD
    ModeStatus hold_status_;

    std::optional<Vector12> q_ref_;
    Vector12 next_change_ = Vector12::Zero();
};

}  // namespace self_righting
