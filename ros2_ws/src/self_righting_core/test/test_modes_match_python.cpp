// Runs each mode on every step recorded from the Python controller. The change
// of the joint reference must be the same in all steps, and the MPC problem in
// the first, middle and last one.

#include <fstream>
#include <iostream>
#include <map>
#include <memory>

#include "self_righting_core/modes/go_safe.hpp"
#include "self_righting_core/modes/prepare.hpp"
#include "self_righting_core/modes/prone.hpp"
#include "test_problems.hpp"

using namespace self_righting;

namespace
{

std::unique_ptr<Mode> create(const std::string & name)
{
    if (name == "GoSafe") return std::make_unique<GoSafe>();
    if (name == "PrepareCW") return std::make_unique<Prepare>(Side::CW);
    if (name == "PrepareCCW") return std::make_unique<Prepare>(Side::CCW);
    if (name == "ProneCW") return std::make_unique<Prone>(Side::CW);
    if (name == "ProneCCW") return std::make_unique<Prone>(Side::CCW);
    return nullptr;  // not written in C++ yet
}

// Python keeps many matrices with 32 bits, so they have 7 correct digits.
void expect_same(const Eigen::MatrixXd & actual, const Eigen::MatrixXd & expected, const char * what)
{
    ASSERT_EQ(actual.rows(), expected.rows()) << what;
    ASSERT_EQ(actual.cols(), expected.cols()) << what;
    for (int i = 0; i < actual.size(); ++i)
    {
        const double a = actual.data()[i];
        const double e = expected.data()[i];
        if (a != e)  // also true for equal infinities
        {
            ASSERT_NEAR(a, e, 1e-6 * (1.0 + std::abs(e)))
                << what << " row " << i % actual.rows() << " column " << i / actual.rows();
        }
    }
}

void expect_same_problem(const MpcProblem & actual, const MpcProblem & expected)
{
    expect_same(actual.A, expected.A, "A");
    expect_same(actual.B, expected.B, "B");
    expect_same(actual.s0, expected.s0, "s0");
    expect_same(actual.Cy, expected.Cy, "Cy");
    expect_same(actual.ref, expected.ref, "ref");
    for (std::size_t k = 0; k < expected.Q.size(); ++k)
    {
        expect_same(actual.Q[k], expected.Q[k], "Q");
        expect_same(actual.R[k], expected.R[k], "R");
    }
    expect_same(actual.C_hard, expected.C_hard, "C_hard");
    expect_same(actual.hard_min, expected.hard_min, "hard_min");
    expect_same(actual.hard_max, expected.hard_max, "hard_max");
    expect_same(actual.C_soft, expected.C_soft, "C_soft");
    expect_same(actual.soft_min, expected.soft_min, "soft_min");
    expect_same(actual.soft_max, expected.soft_max, "soft_max");
    expect_same(actual.soft_weight, expected.soft_weight, "soft_weight");
}

}  // namespace

TEST(Modes, MatchPython)
{
    std::map<std::string, MpcProblem> problems;
    std::ifstream problems_file(DATA_DIR "/mpc_problems.txt");
    int count = 0;
    problems_file >> count;
    for (int i = 0; i < count; ++i)
    {
        const RecordedProblem recorded = read_problem(problems_file);
        problems[recorded.name] = recorded.problem;
    }
    ASSERT_TRUE(problems_file);

    std::ifstream in(DATA_DIR "/modes.txt");
    ASSERT_TRUE(in);
    RobotModel model(URDF_FILE);
    int modes = 0;
    in >> modes;
    ASSERT_GT(modes, 0);
    for (int i = 0; i < modes; ++i)
    {
        std::string name;
        int steps = 0;
        in >> name >> steps;
        const std::unique_ptr<Mode> mode = create(name);

        double largest_error = 0.0;
        int problems_compared = 0;
        for (int step = 0; step < steps; ++step)
        {
            SCOPED_TRACE(name + ", step " + std::to_string(step));
            RobotState state = read_state(in);
            state.torque = read<12, 1>(in);
            const Vector12 q_ref = read<12, 1>(in);
            const Vector12 expected = read<12, 1>(in);
            if (!mode)
            {
                continue;
            }

            model.update(state);
            const Vector12 change = mode->compute(model, state, q_ref);
            ASSERT_NE(mode->solution().status, SolverStatus::FAILED);

            const auto recorded = problems.find(name + "_" + std::to_string(step));
            if (recorded != problems.end())
            {
                expect_same_problem(mode->problem(), recorded->second);
                ++problems_compared;
            }
            largest_error = std::max(largest_error, (change - expected).cwiseAbs().maxCoeff());
        }
        if (mode)
        {
            EXPECT_EQ(problems_compared, 3) << name;
            EXPECT_LT(largest_error, 1e-5) << name;
            std::cout << name << ": " << steps << " steps, largest error " << largest_error << " rad\n";
        }
    }
    ASSERT_TRUE(in) << "data file is shorter than expected";
}
