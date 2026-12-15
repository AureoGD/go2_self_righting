#pragma once

#include <memory>
#include <vector>

#include <Eigen/Dense>

namespace self_righting
{

// Size of the MPC of a mode. It does not change while the mode runs.
struct MpcSize
{
    int horizon;
    int states;  // of the augmented state s = [x, q_ref]
    int inputs;
    int hard;    // hard constraints per step
    int soft;    // soft constraints per step
};

// The MPC that every mode solves, with step k = 0 ... horizon - 1:
//
//   min   sum  |Cy s(k+1) - ref(k)|^2_Q(k)  +  |u(k)|^2_R(k)  +  soft_weight . slack(k)
//
//   s.t.  s(k+1) = A s(k) + B u(k),   s(0) = s0
//         hard_min         <= C_hard s(k+1) <= hard_max
//         soft_min - slack <= C_soft s(k+1) <= soft_max + slack,   slack >= 0
//
// Limits can be +-infinity.
struct MpcProblem
{
    Eigen::MatrixXd A;
    Eigen::MatrixXd B;
    Eigen::VectorXd s0;

    Eigen::MatrixXd Cy;
    Eigen::MatrixXd ref;             // one row per step
    std::vector<Eigen::MatrixXd> Q;  // one matrix per step
    std::vector<Eigen::MatrixXd> R;  // one matrix per step

    Eigen::MatrixXd C_hard;
    Eigen::VectorXd hard_min;
    Eigen::VectorXd hard_max;

    Eigen::MatrixXd C_soft;
    Eigen::VectorXd soft_min;
    Eigen::VectorXd soft_max;
    Eigen::VectorXd soft_weight;
};

enum class SolverStatus
{
    SOLVED,
    INACCURATE,  // stopped early, but the result is good enough to use
    FAILED
};

struct MpcSolution
{
    SolverStatus status = SolverStatus::FAILED;
    Eigen::MatrixXd u;         // one row per step
    int iterations = 0;
    double max_residual = 0.0;
    double solve_time = 0.0;   // s
};

// Solves the MPC with HPIPM (interior point). One solver per mode: the
// constructor reserves the memory for its size.
class MpcSolver
{
public:
    explicit MpcSolver(const MpcSize & size);
    ~MpcSolver();

    // Throws std::invalid_argument if a matrix of the problem has a wrong size.
    MpcSolution solve(const MpcProblem & problem);

private:
    struct Hpipm;
    MpcSize size_;
    std::unique_ptr<Hpipm> hpipm_;
};

}  // namespace self_righting
