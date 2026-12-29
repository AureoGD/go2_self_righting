// Compares the FSM with the Python one.

#include <fstream>
#include <iostream>

#include "self_righting_fsm/self_righting_fsm.hpp"
#include "test_data.hpp"

using namespace self_righting;

namespace
{

constexpr int FIRST_STEP = 100;  // in Python the robot first falls and settles

}  // namespace

// Replays complete self-rightings, CW and CCW, with the C++ scheduler too. The
// mode must be the same as in Python in every step.
TEST(SelfRightingFsm, MatchesPython)
{
    std::ifstream in(CORE_DATA_DIR "/scheduler.txt");
    ASSERT_TRUE(in);

    int runs = 0;
    in >> runs;
    ASSERT_EQ(runs, 2);
    for (const Side side : {Side::CW, Side::CCW})
    {
        int steps = 0;
        int finished_step = -1;
        in >> steps;
        Scheduler scheduler(URDF_FILE);
        scheduler.reset(read<12, 1>(in));
        SelfRightingFsm fsm(side);

        for (int step = 0; step < steps; ++step)
        {
            SCOPED_TRACE("step " + std::to_string(step));
            RobotState state = read_state(in);
            state.torque = read<12, 1>(in);
            for (bool & contact : state.foot_contact)
            {
                in >> contact;
            }
            int expected = 0;
            in >> expected;
            read<36, 1>(in);  // command, tested in self_righting_core

            if (step >= FIRST_STEP)
            {
                const ModeId before = fsm.mode();
                const ModeId mode = fsm.update(state, scheduler.model(), scheduler.status());
                if (mode != before)
                {
                    std::cout << "step " << step << ": mode " << static_cast<int>(mode) << "\n";
                }
            }
            ASSERT_EQ(static_cast<int>(fsm.mode()), expected);
            scheduler.step(state, fsm.mode());
            if (fsm.finished() && finished_step < 0)
            {
                finished_step = step;
            }
        }
        // Python stops when it stands. Here the limit of the speed is higher, so
        // it finishes a little before.
        std::cout << "finished in step " << finished_step << " of " << steps << "\n";
        ASSERT_GE(finished_step, steps - 30);
    }
    ASSERT_TRUE(in) << "data file is shorter than expected";
}

TEST(SelfRightingFsm, ChoosesTheSideLikePython)
{
    std::ifstream in(DATA_DIR "/side.txt");
    ASSERT_TRUE(in);
    const RobotModel model(URDF_FILE);

    int cases = 0;
    in >> cases;
    ASSERT_GT(cases, 0);
    for (int i = 0; i < cases; ++i)
    {
        SCOPED_TRACE("case " + std::to_string(i));
        RobotState state;
        state.q << 0.7, 1.4, -2.6, -0.7, 1.4, -2.6, 0.7, 1.4, -2.6, -0.7, 1.4, -2.6;
        state.orientation.coeffs() = read<4, 1>(in);
        bool cw = false;
        in >> cw;

        SelfRightingFsm fsm;
        EXPECT_EQ(fsm.update(state, model, ModeStatus()), ModeId::GO_SAFE);
        EXPECT_EQ(
            fsm.update(state, model, ModeStatus()), cw ? ModeId::PREPARE_CW : ModeId::PREPARE_CCW);
    }
    ASSERT_TRUE(in);
}

TEST(SelfRightingFsm, HoldsIfNotUpsideDown)
{
    const RobotModel model(URDF_FILE);
    SelfRightingFsm fsm;
    RobotState state;
    EXPECT_EQ(fsm.update(state, model, ModeStatus()), ModeId::HOLD);

    state.orientation = Eigen::Quaterniond(0.0, 1.0, 0.0, 0.0);
    EXPECT_EQ(fsm.update(state, model, ModeStatus()), ModeId::GO_SAFE);
    fsm.reset();
    EXPECT_EQ(fsm.mode(), ModeId::HOLD);
}

// The conditions that count steps, with invented inputs.
TEST(SelfRightingFsm, CountsSteps)
{
    const RobotModel model(URDF_FILE);
    RobotState state;
    ModeStatus status;
    SelfRightingFsm fsm(Side::CW);
    state.orientation = Eigen::Quaterniond(0.0, 1.0, 0.0, 0.0);
    state.q << 0.7, 1.4, -2.6, -0.7, 1.4, -2.6, 0.7, 1.4, -2.6, -0.7, 1.4, -2.6;
    fsm.update(state, model, status);
    ASSERT_EQ(fsm.update(state, model, status), ModeId::PREPARE_CW);

    // The push foot loaded for more than 5 steps, with its leg and the body still
    status.push_force.z() = 20.0;
    for (int i = 0; i < 5; ++i)
    {
        ASSERT_EQ(fsm.update(state, model, status), ModeId::PREPARE_CW);
    }
    ASSERT_EQ(fsm.update(state, model, status), ModeId::ROLL_CW);

    // The foot has to push for 5 steps before it leaves the ground.
    ASSERT_EQ(fsm.update(state, model, status), ModeId::ROLL_CW);
    for (int i = 0; i < 5; ++i)
    {
        ASSERT_EQ(fsm.update(state, model, status), ModeId::ROLL_CW);
        state.foot_contact[RL] = true;
        ASSERT_EQ(fsm.update(state, model, status), ModeId::ROLL_CW);
        state.foot_contact[RL] = false;
    }
    ASSERT_EQ(fsm.update(state, model, status), ModeId::SWING_CW);

    // One foot touches the ground. The other one stays close to its target.
    ASSERT_EQ(fsm.update(state, model, status), ModeId::SWING_CW);
    state.foot_contact[FL] = true;
    status.front_foot_error.setConstant(1.0);
    status.rear_foot_error = Eigen::Vector3d(0.02, 0.0, 0.0);
    for (int i = 0; i < 10; ++i)
    {
        ASSERT_EQ(fsm.update(state, model, status), ModeId::SWING_CW);
    }
    EXPECT_EQ(fsm.update(state, model, status), ModeId::SETTLE_CW);
}

// Prepare ends when the push foot is loaded, its leg does not move and the body is at rest.
TEST(SelfRightingFsm, PrepareNeedsPushForceAndRest)
{
    const RobotModel model(URDF_FILE);
    RobotState state;
    ModeStatus status;
    SelfRightingFsm fsm(Side::CCW);
    state.orientation = Eigen::Quaterniond(0.0, 1.0, 0.0, 0.0);
    state.q << 0.7, 1.4, -2.6, -0.7, 1.4, -2.6, 0.7, 1.4, -2.6, -0.7, 1.4, -2.6;
    fsm.update(state, model, status);
    ASSERT_EQ(fsm.update(state, model, status), ModeId::PREPARE_CCW);

    // Too little force, or the push leg (RR) moving: the steps do not count.
    status.push_force.z() = 10.0;
    for (int i = 0; i < 20; ++i)
    {
        ASSERT_EQ(fsm.update(state, model, status), ModeId::PREPARE_CCW);
    }
    status.push_force.z() = 20.0;
    state.dq[3 * RR + 1] = 0.5;
    for (int i = 0; i < 20; ++i)
    {
        ASSERT_EQ(fsm.update(state, model, status), ModeId::PREPARE_CCW);
    }

    // The steps count, but the body moves.
    state.dq.setZero();
    state.base_velocity = Eigen::Vector3d(0.1, 0.0, 0.0);
    for (int i = 0; i < 20; ++i)
    {
        ASSERT_EQ(fsm.update(state, model, status), ModeId::PREPARE_CCW);
    }
    state.angular_velocity = Eigen::Vector3d(0.0, 0.2, 0.0);
    state.base_velocity.setZero();
    ASSERT_EQ(fsm.update(state, model, status), ModeId::PREPARE_CCW);

    state.angular_velocity.setZero();
    EXPECT_EQ(fsm.update(state, model, status), ModeId::ROLL_CCW);
}
