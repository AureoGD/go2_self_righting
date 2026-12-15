#pragma once

#include "self_righting_core/modes/joint_mode.hpp"

namespace self_righting
{

// After the roll, brings the legs under the body in four stages. At the end the
// robot lies on its belly, ready to stand up.
class Prone : public JointMode
{
public:
    explicit Prone(Side side);

private:
    enum class Stage
    {
        START,
        FOLD_FREE_CALVES,
        CENTER_PIVOT_HIPS,
        FOLD_LEGS,
        FINAL
    };

    bool build(const RobotModel & model, const RobotState & state, const Vector12 & q_ref) override;

    // True if these joints are close to the target
    bool arrived(const RobotState & state, int joint_a, int joint_b) const;

    const SideLegs legs_;
    Stage stage_{Stage::START};
    Vector12 target_;
};

}  // namespace self_righting
