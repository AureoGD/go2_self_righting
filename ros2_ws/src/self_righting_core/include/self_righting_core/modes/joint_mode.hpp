#pragma once

#include "self_righting_core/mode.hpp"

namespace self_righting
{

// Common part of GoSafe, Prepare and Prone: the MPC predicts only the joints,
// s = [q, q_ref], and takes them to a target within the angle and torque limits.
class JointMode : public Mode
{
protected:
    explicit JointMode(int soft);

    // Changes the target of the joints
    void set_target(const Vector12 & q);

    bool build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref) override;
};

}  // namespace self_righting
