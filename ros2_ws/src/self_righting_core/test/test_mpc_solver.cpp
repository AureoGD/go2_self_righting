// Solves MPC problems recorded from every mode of the Python controller and
// compares the result with the one that Python used.

#include <fstream>
#include <iostream>
#include <limits>

#include "test_problems.hpp"

using namespace self_righting;

namespace
{

// Cost of a solution, with the smallest slack that it needs
double cost(const MpcProblem & p, const Eigen::MatrixXd & u)
{
    double total = 0.0;
    Eigen::VectorXd s = p.s0;
    for (int k = 0; k < u.rows(); ++k)
    {
        s = p.A * s + p.B * u.row(k).transpose();
        const Eigen::VectorXd error = p.Cy * s - p.ref.row(k).transpose();
        const Eigen::ArrayXd soft = p.C_soft * s;
        const Eigen::ArrayXd slack =
            (p.soft_min.array() - soft).max(soft - p.soft_max.array()).max(0.0);
        total += error.dot(p.Q[k] * error) + u.row(k) * p.R[k] * u.row(k).transpose();
        total += (slack * p.soft_weight.array()).sum();
    }
    return total;
}

// Move one joint to ref. Its reference may not pass `limit`.
MpcProblem one_joint_problem(double ref, double limit)
{
    MpcProblem p;
    p.A.setIdentity(1, 1);
    p.B.setIdentity(1, 1);
    p.s0.setZero(1);
    p.Cy.setIdentity(1, 1);
    p.ref.setConstant(5, 1, ref);
    p.Q.assign(5, Eigen::MatrixXd::Constant(1, 1, 1.0));
    p.R.assign(5, Eigen::MatrixXd::Constant(1, 1, 0.01));
    p.C_hard.setIdentity(1, 1);
    p.hard_min.setConstant(1, -std::numeric_limits<double>::infinity());
    p.hard_max.setConstant(1, limit);
    p.C_soft.setZero(0, 1);
    return p;
}

}  // namespace

TEST(MpcSolver, MatchesPython)
{
    std::ifstream in(DATA_DIR "/mpc_problems.txt");
    ASSERT_TRUE(in);

    int cases = 0;
    in >> cases;
    ASSERT_GT(cases, 0);
    for (int i = 0; i < cases; ++i)
    {
        const RecordedProblem recorded = read_problem(in);
        const std::string & name = recorded.name;
        const MpcProblem & p = recorded.problem;
        const Eigen::MatrixXd & expected = recorded.u;
        SCOPED_TRACE(name);

        const MpcSolution solution = MpcSolver(recorded.size).solve(p);
        EXPECT_NE(solution.status, SolverStatus::FAILED);

        // The optimum can be very flat: rounding alone changes some inputs of
        // Settle by 1e-3, with the same cost. So the cost is the strict test. Its
        // limit: HPIPM accepts an error of 1e-6 in each of the hundreds of
        // constraints, which can add up to some 1e-4 of cost.
        const double python_cost = cost(p, expected);
        const double cost_error =
            std::abs(cost(p, solution.u) - python_cost) / (1.0 + python_cost);
        const double error = (solution.u - expected).row(0).cwiseAbs().maxCoeff();
        EXPECT_LT(cost_error, 1e-4);
        EXPECT_LT(error, 1e-3);
        std::cout << name << ": cost error " << cost_error << ", first input error " << error << ", " << solution.iterations << " iterations, "
                  << 1e3 * solution.solve_time << " ms\n";
    }
    ASSERT_TRUE(in) << "data file is shorter than expected";
}

TEST(MpcSolver, RespectsHardLimit)
{
    MpcSolver solver({5, 1, 1, 1, 0});
    EXPECT_NEAR(solver.solve(one_joint_problem(1.0, 10.0)).u.sum(), 1.0, 1e-3);
    EXPECT_NEAR(solver.solve(one_joint_problem(1.0, 0.5)).u.sum(), 0.5, 1e-3);
}

TEST(MpcSolver, ReportsFailure)
{
    MpcSolver solver({5, 1, 1, 1, 0});

    // NaN in the state
    MpcProblem p = one_joint_problem(1.0, 10.0);
    p.s0[0] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(solver.solve(p).status, SolverStatus::FAILED);

    // Minimum above the maximum
    p = one_joint_problem(1.0, 0.5);
    p.hard_min[0] = 1.0;
    EXPECT_EQ(solver.solve(p).status, SolverStatus::FAILED);

    // No solution: the input does not act on the joint, which is over its limit
    p = one_joint_problem(1.0, 0.5);
    p.B.setZero();
    p.s0[0] = 1.0;
    EXPECT_EQ(solver.solve(p).status, SolverStatus::FAILED);

    // And the solver still works afterwards
    EXPECT_EQ(solver.solve(one_joint_problem(1.0, 10.0)).status, SolverStatus::SOLVED);

    // Wrong size
    p.A.setIdentity(2, 2);
    EXPECT_THROW(solver.solve(p), std::invalid_argument);
}
