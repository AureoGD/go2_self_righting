// Runs each mode on every step recorded from the Python controller. The change
// of the joint reference must be the same in all steps, and the MPC problem in
// the first, middle and last one.

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <numeric>
#include <stdexcept>

#include "self_righting_core/modes/go_safe.hpp"
#include "self_righting_core/modes/prepare.hpp"
#include "self_righting_core/modes/prone.hpp"
#include "self_righting_core/modes/roll.hpp"
#include "self_righting_core/modes/settle.hpp"
#include "self_righting_core/modes/stand_up.hpp"
#include "self_righting_core/modes/swing.hpp"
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
    if (name == "RollCW") return std::make_unique<Roll>(Side::CW);
    if (name == "RollCCW") return std::make_unique<Roll>(Side::CCW);
    if (name == "SettleCW") return std::make_unique<Settle>(Side::CW);
    if (name == "SettleCCW") return std::make_unique<Settle>(Side::CCW);
    if (name == "SwingLegCW") return std::make_unique<Swing>(Side::CW);
    if (name == "SwingLegCCW") return std::make_unique<Swing>(Side::CCW);
    if (name == "StandUpCW" || name == "StandUpCCW") return std::make_unique<StandUp>();
    throw std::invalid_argument("Unknown mode " + name);
}

// Python keeps many matrices with 32 bits, so the numbers of a row have 6 to 7
// correct digits with respect to the largest one.
void expect_same(const Eigen::MatrixXd & actual, const Eigen::MatrixXd & expected, const char * what)
{
    ASSERT_EQ(actual.rows(), expected.rows()) << what;
    ASSERT_EQ(actual.cols(), expected.cols()) << what;
    for (int r = 0; r < actual.rows(); ++r)
    {
        double largest = 1.0;
        for (int c = 0; c < actual.cols(); ++c)
        {
            if (std::isfinite(expected(r, c)))
            {
                largest = std::max(largest, std::abs(expected(r, c)));
            }
        }
        for (int c = 0; c < actual.cols(); ++c)
        {
            if (actual(r, c) != expected(r, c))  // false for equal infinities
            {
                // Python computes in float32: through the pseudo-inverse of the
                // contact Jacobian (friction rows of Settle) it differs up to 5e-6.
                ASSERT_NEAR(actual(r, c), expected(r, c), 1e-5 * largest)
                    << what << " row " << r << " column " << c;
            }
        }
    }
}

// The limits of the CoM can start at another corner of the support polygon. So
// the constraints, with one column per item, are sorted before comparing them.
Eigen::MatrixXd sorted(const std::vector<Eigen::MatrixXd> & columns)
{
    Eigen::MatrixXd all(columns[0].rows(), 0);
    for (const Eigen::MatrixXd & m : columns)
    {
        Eigen::MatrixXd joined(all.rows(), all.cols() + m.cols());
        joined << all, m;
        all = joined;
    }

    std::vector<int> order(all.rows());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&all](int a, int b) {
        for (int c = 0; c < all.cols(); ++c)
        {
            if (all(a, c) != all(b, c) && !(std::abs(all(a, c) - all(b, c)) < 1e-4))
            {
                return all(a, c) < all(b, c);
            }
        }
        return false;
    });

    Eigen::MatrixXd result(all.rows(), all.cols());
    for (int r = 0; r < all.rows(); ++r)
    {
        result.row(r) = all.row(order[r]);
    }
    return result;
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
    expect_same(
        sorted({actual.C_hard, actual.hard_min, actual.hard_max}),
        sorted({expected.C_hard, expected.hard_min, expected.hard_max}), "hard constraints");
    expect_same(
        sorted({actual.C_soft, actual.soft_min, actual.soft_max, actual.soft_weight}),
        sorted({expected.C_soft, expected.soft_min, expected.soft_max, expected.soft_weight}),
        "soft constraints");
}

}  // namespace

TEST(Modes, MatchPython)
{
    std::map<std::string, RecordedProblem> problems;
    std::ifstream problems_file(DATA_DIR "/mpc_problems.txt");
    int count = 0;
    problems_file >> count;
    for (int i = 0; i < count; ++i)
    {
        const RecordedProblem recorded = read_problem(problems_file);
        problems[recorded.name] = recorded;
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
        double cost_error = 0.0;
        int problems_compared = 0;
        for (int step = 0; step < steps; ++step)
        {
            SCOPED_TRACE(name + ", step " + std::to_string(step));
            RobotState state = read_state(in);
            state.torque = read<12, 1>(in);
            const Vector12 q_ref = read<12, 1>(in);
            const Vector12 expected = read<12, 1>(in);

            model.update(state);
            const Vector12 change = mode->compute(model, state, q_ref);
            ASSERT_NE(mode->solution().status, SolverStatus::FAILED);

            const auto recorded = problems.find(name + "_" + std::to_string(step));
            if (recorded != problems.end())
            {
                const MpcProblem & python = recorded->second.problem;
                expect_same_problem(mode->problem(), python);
                ++problems_compared;

                const double python_cost = cost(python, recorded->second.u);
                cost_error = std::max(
                    cost_error, std::abs(cost(python, mode->solution().u) - python_cost) /
                                    (1.0 + python_cost));
            }
            largest_error = std::max(largest_error, (change - expected).cwiseAbs().maxCoeff());
        }
        EXPECT_EQ(problems_compared, 3) << name;
        EXPECT_LT(cost_error, 1e-4) << name;

        // With the body model the optimum is flat: the 32-bit rounding alone
        // changes the result of Python by up to 2e-3 rad, with the same cost.
        // The solver also starts from another point than in Python. Compared with
        // a very precise solution, both have the same error.
        const bool only_joints = dynamic_cast<JointMode *>(mode.get()) != nullptr;
        EXPECT_LT(largest_error, only_joints ? 1e-3 : 4e-3) << name;
        std::cout << name << ": " << steps << " steps, largest error " << largest_error << " rad, cost error "
                  << cost_error << "\n";
    }
    ASSERT_TRUE(in) << "data file is shorter than expected";
}
