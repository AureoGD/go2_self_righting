#include "self_righting_core/scheduler.hpp"

#include "self_righting_core/modes/go_safe.hpp"
#include "self_righting_core/modes/prepare.hpp"
#include "self_righting_core/modes/prone.hpp"
#include "self_righting_core/modes/roll.hpp"
#include "self_righting_core/modes/settle.hpp"
#include "self_righting_core/modes/stand_up.hpp"
#include "self_righting_core/modes/swing.hpp"

namespace self_righting
{

namespace
{

const Vector12 HOLD_KP = Vector12::Constant(50.0);
const Vector12 HOLD_KD = Vector12::Constant(3.0);

std::unique_ptr<Mode> create_mode(ModeId id)
{
    switch (id)
    {
        case ModeId::HOLD: return nullptr;
        case ModeId::GO_SAFE: return std::make_unique<GoSafe>();
        case ModeId::PREPARE_CW: return std::make_unique<Prepare>(Side::CW);
        case ModeId::ROLL_CW: return std::make_unique<Roll>(Side::CW);
        case ModeId::SWING_CW: return std::make_unique<Swing>(Side::CW);
        case ModeId::SETTLE_CW: return std::make_unique<Settle>(Side::CW);
        case ModeId::PRONE_CW: return std::make_unique<Prone>(Side::CW);
        case ModeId::STAND_UP: return std::make_unique<StandUp>();
        case ModeId::PREPARE_CCW: return std::make_unique<Prepare>(Side::CCW);
        case ModeId::ROLL_CCW: return std::make_unique<Roll>(Side::CCW);
        case ModeId::SWING_CCW: return std::make_unique<Swing>(Side::CCW);
        case ModeId::SETTLE_CCW: return std::make_unique<Settle>(Side::CCW);
        case ModeId::PRONE_CCW: return std::make_unique<Prone>(Side::CCW);
    }
    return nullptr;  // unknown number: hold
}

}  // namespace

JointCommand Scheduler::step(const RobotState & state, ModeId mode)
{
    model_.update(state);

    if (!q_ref_)
    {
        q_ref_ = state.q;
    }
    *q_ref_ += next_change_;

    if (mode != mode_id_)
    {
        mode_ = create_mode(mode);
        mode_id_ = mode;
    }

    if (!mode_)
    {
        next_change_.setZero();
        return {*q_ref_, HOLD_KP, HOLD_KD};
    }
    next_change_ = mode_->compute(model_, state, *q_ref_);
    return {*q_ref_, mode_->kp(), mode_->kd()};
}

void Scheduler::reset(const Vector12 & q_ref)
{
    mode_id_ = ModeId::HOLD;
    mode_.reset();
    q_ref_ = q_ref;
    next_change_.setZero();
}

}  // namespace self_righting
