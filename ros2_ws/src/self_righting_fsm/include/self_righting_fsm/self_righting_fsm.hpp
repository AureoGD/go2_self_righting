#pragma once

#include <optional>

#include "self_righting_core/scheduler.hpp"

namespace self_righting
{

// Chooses the mode of the Scheduler:
//
//   HOLD -> GO_SAFE -> PREPARE -> ROLL -> SWING -> SETTLE -> PRONE -> STAND_UP
//
// It starts when the robot is upside down.
class SelfRightingFsm
{
public:
    // Without a side, it takes the one to which the robot is leaning.
    explicit SelfRightingFsm(std::optional<Side> side = std::nullopt) : side_(side) {}

    // Call once per control step, before Scheduler::step():
    //
    //     mode = fsm.update(state, scheduler.model(), scheduler.status());
    //     command = scheduler.step(state, mode);
    //
    // So the CoM and the feet are the ones of the last step, as in Python.
    ModeId update(const RobotState & state, const RobotModel & model, const ModeStatus & status);

    // Back to HOLD
    void reset();

    ModeId mode() const { return mode_; }
    bool finished() const { return finished_; }  // the robot stands

private:
    ModeId next_mode(const RobotState & state, const RobotModel & model, const ModeStatus & status);

    // Conditions to leave each mode. Some count steps, so call them once per step.
    bool prepared(const RobotState & state, const ModeStatus & status, Side side);
    bool pushed(const RobotState & state, Side side);
    bool feet_landed(const RobotState & state, const ModeStatus & status, Side side);
    bool standing(const RobotModel & model) const;

    std::optional<Side> side_;
    ModeId mode_{ModeId::HOLD};
    bool finished_{false};

    // Steps with the front / rear shoulder loaded, foot pushing or foot close to its target.
    // They start from zero in every mode.
    int front_count_{0};
    int rear_count_{0};

    double prone_height_{0.0};  // of the CoM at the start of STAND_UP
};

}  // namespace self_righting
