#pragma once

#include "self_righting_core/modes/joint_mode.hpp"

namespace self_righting
{

// Folds the legs to a safe position, without hitting each other.
class GoSafe : public JointMode
{
public:
    GoSafe();

private:
    bool build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref) override;
};

}  // namespace self_righting
