// Replays complete self-rightings of the Python controller, CW and CCW. The
// scheduler gets the recorded states and mode numbers, but keeps its own q_ref.

#include <fstream>
#include <iostream>

#include "self_righting_core/scheduler.hpp"
#include "test_data.hpp"

using namespace self_righting;

TEST(Scheduler, MatchesPython)
{
    std::ifstream in(DATA_DIR "/scheduler.txt");
    ASSERT_TRUE(in);
    Scheduler scheduler(URDF_FILE);

    int runs = 0;
    in >> runs;
    ASSERT_GT(runs, 0);
    for (int run = 0; run < runs; ++run)
    {
        int steps = 0;
        in >> steps;
        scheduler.reset(read<12, 1>(in));

        double largest_error = 0.0;
        int mode_changes = 0;
        for (int step = 0; step < steps; ++step)
        {
            RobotState state = read_state(in);
            state.torque = read<12, 1>(in);
            for (bool & contact : state.foot_contact)
            {
                in >> contact;
            }
            int mode = 0;
            in >> mode;
            const ModeId before = scheduler.mode_id();
            SCOPED_TRACE("run " + std::to_string(run) + ", step " + std::to_string(step) +
                         ", mode " + std::to_string(mode));

            const JointCommand command = scheduler.step(state, static_cast<ModeId>(mode));

            ASSERT_NE(scheduler.status().solver, SolverStatus::FAILED);
            const double error = (command.q_ref - read<12, 1>(in)).cwiseAbs().maxCoeff();
            // The differences of all the steps add up. In Swing the solver of Python
            // is less precise: a very precise solution differs from it by 0.017 rad.
            ASSERT_LT(error, 2e-2);
            expect_near(command.kp, read<12, 1>(in), "kp");
            expect_near(command.kd, read<12, 1>(in), "kd");
            largest_error = std::max(largest_error, error);
            mode_changes += scheduler.mode_id() != before;
        }
        EXPECT_GE(mode_changes, 7);
        std::cout << "run " << run << ": " << steps << " steps, " << mode_changes
                  << " mode changes, largest q_ref error " << largest_error << " rad\n";
    }
    ASSERT_TRUE(in) << "data file is shorter than expected";
}

TEST(Scheduler, ModesStartWithoutMemory)
{
    Scheduler scheduler(URDF_FILE);
    RobotState centered;
    centered.q << 0.0, 1.4, -2.7, 0.0, 1.4, -2.7, 0.0, 1.4, -2.7, 0.0, 1.4, -2.7;
    RobotState folded;
    folded.q << -0.5, 1.4, -2.7, 0.5, 1.4, -2.7, -0.5, 1.4, -2.7, 0.5, 1.4, -2.7;

    // Prone finishes only if the hips pass through the center before.
    scheduler.step(centered, ModeId::PRONE_CW);
    scheduler.step(folded, ModeId::PRONE_CW);
    EXPECT_TRUE(scheduler.status().prone_finished);

    scheduler.step(folded, ModeId::HOLD);
    EXPECT_FALSE(scheduler.status().prone_finished);

    scheduler.step(folded, ModeId::PRONE_CW);
    EXPECT_FALSE(scheduler.status().prone_finished);
}

TEST(Scheduler, HoldKeepsTheReference)
{
    Scheduler scheduler(URDF_FILE);
    RobotState state;
    state.q.setConstant(0.1);

    // Without reset, the reference starts at the measured joints.
    EXPECT_EQ(scheduler.step(state, ModeId::HOLD).q_ref, state.q);

    const Vector12 reference = state.q;
    state.q.setConstant(0.3);
    EXPECT_EQ(scheduler.step(state, ModeId::HOLD).q_ref, reference);
    EXPECT_EQ(scheduler.step(state, static_cast<ModeId>(99)).q_ref, reference);

    // The change calculated in a step is applied in the next one.
    EXPECT_EQ(scheduler.step(state, ModeId::GO_SAFE).q_ref, reference);
    EXPECT_NE(scheduler.step(state, ModeId::GO_SAFE).q_ref, reference);
}
