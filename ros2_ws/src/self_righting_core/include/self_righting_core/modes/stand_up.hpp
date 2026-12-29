#pragma once

#include "self_righting_core/modes/body_mode.hpp"

namespace self_righting
{

// From the prone position, raises the body on the four feet.
class StandUp : public BodyMode
{
public:
    StandUp();

private:
    bool build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref) override;

    bool started_{false};
    // Two stages: the torso parallel to the feet while the robot rises, level
    // once the CoM has risen LEVEL_RISE. The switch is kept.
    bool level_{false};
    double start_com_z_{0.0};
};

}  // namespace self_righting
