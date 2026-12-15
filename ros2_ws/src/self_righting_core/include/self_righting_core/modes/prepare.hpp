#pragma once

#include "self_righting_core/modes/joint_mode.hpp"

namespace self_righting
{

// With the robot on its back, places the legs to start the roll. The pivot legs
// press their shoulders against the ground.
class Prepare : public JointMode
{
public:
    explicit Prepare(Side side);

private:
    bool build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref) override;

    // Keeps the knee of the free rear leg away from the top of the body.
    void limit_knee(const RobotModel & model, const RobotState & state);

    // Limits the vertical force of a shoulder, or leaves it free.
    void limit_shoulder_force(int row, const RobotModel & model, Leg leg, bool active);

    const SideLegs legs_;
    int front_loaded_steps_{0};
};

}  // namespace self_righting
