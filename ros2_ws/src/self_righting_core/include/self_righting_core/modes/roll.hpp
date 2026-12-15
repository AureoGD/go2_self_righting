#pragma once

#include "self_righting_core/capture_point.hpp"
#include "self_righting_core/modes/body_mode.hpp"

namespace self_righting
{

// Rolls the robot over the shoulders of the pivot legs, pushing with the free
// rear foot, until the capture point passes them.
class Roll : public BodyMode
{
public:
    explicit Roll(Side side);

private:
    bool build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref) override;

    const SideLegs legs_;
    CapturePoint capture_point_;
};

}  // namespace self_righting
