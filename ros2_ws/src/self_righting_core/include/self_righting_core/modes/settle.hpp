#pragma once

#include "self_righting_core/modes/body_mode.hpp"

namespace self_righting
{

// With the free feet on the ground and the robot still on the shoulders of the
// pivot legs, levels the body and folds the pivot legs.
class Settle : public BodyMode
{
public:
    explicit Settle(Side side);

private:
    bool build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref) override;

    const SideLegs legs_;
};

}  // namespace self_righting
