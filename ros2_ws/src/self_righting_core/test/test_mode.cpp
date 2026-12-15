// Tests what all modes share, with a small mode that moves the joints to a target.

#include <limits>

#include "self_righting_core/mode.hpp"
#include "test_data.hpp"

using namespace self_righting;

namespace
{

constexpr double SPEED = 10.0;  // 1/s: dq/dt = SPEED (q_ref - q)

class MoveJoints : public Mode
{
public:
    MoveJoints() : Mode(20, 12, 12, 0)
    {
        const Eigen::MatrixXd identity = Eigen::MatrixXd::Identity(12, 12);
        set_dynamics(-SPEED * identity, SPEED * identity);
        problem_.Cy.setIdentity(12, 24);
        problem_.ref.setConstant(horizon_, 12, 0.5);
        problem_.Q.assign(horizon_, identity);
        problem_.R.assign(horizon_, identity);
        problem_.C_hard.rightCols<12>().setIdentity();
        problem_.hard_min.setConstant(-0.6);
        problem_.hard_max.setConstant(0.6);
    }

    bool possible = true;

private:
    bool build(const RobotModel &, const RobotState & state, const Vector12 & q_ref) override
    {
        problem_.s0 << state.q, q_ref;
        return possible;
    }
};

}  // namespace

TEST(Mode, MovesTheJoints)
{
    const RobotModel model(URDF_FILE);
    MoveJoints mode;
    RobotState state;
    Vector12 q_ref = Vector12::Zero();

    for (int step = 0; step < 200; ++step)
    {
        const Vector12 change = mode.compute(model, state, q_ref);
        ASSERT_EQ(mode.solution().status, SolverStatus::SOLVED);
        state.q += CONTROL_PERIOD * SPEED * (q_ref - state.q);
        q_ref += change;
        ASSERT_LT(q_ref.maxCoeff(), 0.6 + 1e-4);
    }
    EXPECT_NEAR(state.q.minCoeff(), 0.5, 1e-2);
    EXPECT_NEAR(state.q.maxCoeff(), 0.5, 1e-2);
}

TEST(Mode, ReturnsZeroOnFailure)
{
    const RobotModel model(URDF_FILE);
    MoveJoints mode;
    RobotState state;
    EXPECT_GT(mode.compute(model, state, Vector12::Zero()).norm(), 0.0);

    mode.possible = false;
    EXPECT_EQ(mode.compute(model, state, Vector12::Zero()), Vector12::Zero());
    EXPECT_EQ(mode.solution().status, SolverStatus::FAILED);

    mode.possible = true;
    state.q[3] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(mode.compute(model, state, Vector12::Zero()), Vector12::Zero());
    EXPECT_EQ(mode.solution().status, SolverStatus::FAILED);
}
