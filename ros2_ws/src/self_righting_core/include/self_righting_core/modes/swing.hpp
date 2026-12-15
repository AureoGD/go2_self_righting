#pragma once

#include "self_righting_core/capture_point.hpp"
#include "self_righting_core/modes/body_mode.hpp"
#include "self_righting_core/swing_planner.hpp"

namespace self_righting
{

// With the robot on the shoulders of the pivot legs, takes the free feet over
// the body to the ground on the other side.
class Swing : public BodyMode
{
public:
    explicit Swing(Side side);

private:
    bool build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref) override;

    // Adds the motion of a free foot to Ac_ and Bc_
    void add_foot(
        int row, const RobotModel & model, Leg free_leg, Leg pivot_leg);

    const SideLegs legs_;
    CapturePoint capture_point_;
    SwingPlanner planner_;
    bool started_{false};
};

}  // namespace self_righting
