#include "self_righting_core/mpc_solver.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>

extern "C" {
#include <hpipm_d_ocp_qp.h>
#include <hpipm_d_ocp_qp_dim.h>
#include <hpipm_d_ocp_qp_ipm.h>
#include <hpipm_d_ocp_qp_sol.h>
}

namespace self_righting
{

namespace
{

constexpr double TOLERANCE = 1e-6;
constexpr int MAX_ITERATIONS = 100;
constexpr double FIRST_BARRIER = 100.0;  // HPIPM's mu0
constexpr double ACCEPTED_RESIDUAL = 1e-4;  // when HPIPM stops before TOLERANCE
constexpr double ACCEPTED_VIOLATION = 1e-3;  // of the hard limits
constexpr double QUADRATIC_SLACK_WEIGHT = 1e-6;

void check_size(const Eigen::MatrixXd & m, int rows, int cols, const std::string & name)
{
    if (m.rows() != rows || m.cols() != cols)
    {
        throw std::invalid_argument(
            "MPC matrix " + name + " is " + std::to_string(m.rows()) + "x" +
            std::to_string(m.cols()) + ", expected " + std::to_string(rows) + "x" +
            std::to_string(cols));
    }
}

void check_sizes(const MpcProblem & p, const MpcSize & size)
{
    const int outputs = static_cast<int>(p.Cy.rows());
    check_size(p.A, size.states, size.states, "A");
    check_size(p.B, size.states, size.inputs, "B");
    check_size(p.s0, size.states, 1, "s0");
    check_size(p.Cy, outputs, size.states, "Cy");
    check_size(p.ref, size.horizon, outputs, "ref");
    check_size(p.C_hard, size.hard, size.states, "C_hard");
    check_size(p.hard_min, size.hard, 1, "hard_min");
    check_size(p.hard_max, size.hard, 1, "hard_max");
    check_size(p.C_soft, size.soft, size.states, "C_soft");
    check_size(p.soft_min, size.soft, 1, "soft_min");
    check_size(p.soft_max, size.soft, 1, "soft_max");
    check_size(p.soft_weight, size.soft, 1, "soft_weight");

    if (static_cast<int>(p.Q.size()) != size.horizon || static_cast<int>(p.R.size()) != size.horizon)
    {
        throw std::invalid_argument("The MPC needs one Q and one R per step");
    }
    for (int k = 0; k < size.horizon; ++k)
    {
        check_size(p.Q[k], outputs, outputs, "Q");
        check_size(p.R[k], size.inputs, size.inputs, "R");
    }
}

// True if the solver can work with the numbers: no NaN, and no minimum above
// its maximum.
bool is_valid(const MpcProblem & p)
{
    return p.A.allFinite() && p.B.allFinite() && p.s0.allFinite() && p.Cy.allFinite() &&
           p.ref.allFinite() && p.C_hard.allFinite() && p.C_soft.allFinite() &&
           (p.hard_min.array() <= p.hard_max.array()).all() &&
           (p.soft_min.array() <= p.soft_max.array()).all();
}

// HPIPM can report a small residual for a problem without solution. So check
// that the inputs really keep the predicted states inside the hard limits.
bool respects_hard_limits(const MpcProblem & p, const Eigen::MatrixXd & u)
{
    Eigen::VectorXd s = p.s0;
    for (int k = 0; k < u.rows(); ++k)
    {
        s = p.A * s + p.B * u.row(k).transpose();
        const Eigen::ArrayXd value = p.C_hard * s;
        if ((value < p.hard_min.array() - ACCEPTED_VIOLATION).any() ||
            (value > p.hard_max.array() + ACCEPTED_VIOLATION).any())
        {
            return false;
        }
    }
    return true;
}

// HPIPM functions take non-const pointers, but only read from them.
double * data(const Eigen::MatrixXd & m) { return const_cast<double *>(m.data()); }
double * data(const Eigen::VectorXd & v) { return const_cast<double *>(v.data()); }

}  // namespace

// HPIPM structures and the memory that they point to
struct MpcSolver::Hpipm
{
    std::vector<char> dim_memory;
    std::vector<char> qp_memory;
    std::vector<char> solution_memory;
    std::vector<char> options_memory;
    std::vector<char> workspace_memory;

    d_ocp_qp_dim dim;
    d_ocp_qp qp;
    d_ocp_qp_sol solution;
    d_ocp_qp_ipm_arg options;
    d_ocp_qp_ipm_ws workspace;
};

MpcSolver::MpcSolver(const MpcSize & size) : size_(size), hpipm_(std::make_unique<Hpipm>())
{
    Hpipm & h = *hpipm_;
    const int N = size.horizon;

    // HPIPM has steps 0 ... N. Step 0 has no state, because s0 is known, and
    // step N has only the state.
    std::vector<int> states(N + 1, size.states);
    std::vector<int> inputs(N + 1, size.inputs);
    std::vector<int> constraints(N + 1, size.hard + size.soft);
    std::vector<int> slacks(N + 1, size.soft);
    std::vector<int> boxes(N + 1, 0);
    states[0] = 0;
    inputs[N] = 0;
    constraints[N] = 0;
    slacks[N] = 0;

    h.dim_memory.resize(d_ocp_qp_dim_memsize(N));
    d_ocp_qp_dim_create(N, &h.dim, h.dim_memory.data());
    d_ocp_qp_dim_set_all(
        states.data(), inputs.data(), boxes.data(), boxes.data(), constraints.data(), slacks.data(),
        &h.dim);

    h.qp_memory.resize(d_ocp_qp_memsize(&h.dim));
    d_ocp_qp_create(&h.dim, &h.qp, h.qp_memory.data());
    d_ocp_qp_set_all_zero(&h.qp);

    h.solution_memory.resize(d_ocp_qp_sol_memsize(&h.dim));
    d_ocp_qp_sol_create(&h.dim, &h.solution, h.solution_memory.data());

    h.options_memory.resize(d_ocp_qp_ipm_arg_memsize(&h.dim));
    d_ocp_qp_ipm_arg_create(&h.dim, &h.options, h.options_memory.data());
    d_ocp_qp_ipm_arg_set_default(SPEED_ABS, &h.options);
    int iterations = MAX_ITERATIONS;
    double tolerance = TOLERANCE;
    d_ocp_qp_ipm_arg_set_iter_max(&iterations, &h.options);

    // Every solve starts with all the slacks equal to sqrt(FIRST_BARRIER). The
    // default of HPIPM calculates them from the limits, and then StandUp needs
    // up to 38 iterations instead of 9.
    // There is no warm start: it is faster on average, but when the limits
    // change suddenly (Prepare) it needed up to 47 iterations instead of 13.
    int equal_slacks = 0;
    double first_barrier = FIRST_BARRIER;
    d_ocp_qp_ipm_arg_set_t0_init(&equal_slacks, &h.options);
    d_ocp_qp_ipm_arg_set_mu0(&first_barrier, &h.options);

    d_ocp_qp_ipm_arg_set_tol_stat(&tolerance, &h.options);
    d_ocp_qp_ipm_arg_set_tol_eq(&tolerance, &h.options);
    d_ocp_qp_ipm_arg_set_tol_ineq(&tolerance, &h.options);
    d_ocp_qp_ipm_arg_set_tol_comp(&tolerance, &h.options);

    h.workspace_memory.resize(d_ocp_qp_ipm_ws_memsize(&h.dim, &h.options));
    d_ocp_qp_ipm_ws_create(&h.dim, &h.options, &h.workspace, h.workspace_memory.data());

    // The soft constraints are the last rows.
    std::vector<int> soft_rows;
    for (int i = 0; i < size.soft; ++i)
    {
        soft_rows.push_back(size.hard + i);
    }
    for (int k = 0; k < N && size.soft > 0; ++k)
    {
        d_ocp_qp_set_idxs(k, soft_rows.data(), &h.qp);
    }
}

MpcSolver::~MpcSolver() = default;

MpcSolution MpcSolver::solve(const MpcProblem & p)
{
    check_sizes(p, size_);
    MpcSolution result;
    result.u.setZero(size_.horizon, size_.inputs);
    if (!is_valid(p))
    {
        return result;  // FAILED
    }

    d_ocp_qp * qp = &hpipm_->qp;
    const int N = size_.horizon;

    // Dynamics
    const Eigen::VectorXd first = p.A * p.s0;
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(size_.states);
    for (int k = 0; k < N; ++k)
    {
        if (k > 0)
        {
            d_ocp_qp_set_A(k, data(p.A), qp);
        }
        d_ocp_qp_set_B(k, data(p.B), qp);
        d_ocp_qp_set_b(k, data(k == 0 ? first : zero), qp);
    }

    // Cost. HPIPM minimises 1/2 s'Qs + q's, hence the factors 2.
    for (int k = 0; k < N; ++k)
    {
        const Eigen::MatrixXd Q = 2.0 * p.Cy.transpose() * p.Q[k] * p.Cy;
        const Eigen::VectorXd q = -2.0 * p.Cy.transpose() * (p.Q[k] * p.ref.row(k).transpose());
        const Eigen::MatrixXd R = 2.0 * p.R[k];
        d_ocp_qp_set_Q(k + 1, data(Q), qp);
        d_ocp_qp_set_q(k + 1, data(q), qp);
        d_ocp_qp_set_R(k, data(R), qp);
    }

    // Constraints, written on s(k) and u(k): C s(k+1) = C A s(k) + C B u(k)
    Eigen::MatrixXd C(size_.hard + size_.soft, size_.states);
    Eigen::VectorXd lower(C.rows());
    Eigen::VectorXd upper(C.rows());
    C << p.C_hard, p.C_soft;
    lower << p.hard_min, p.soft_min;
    upper << p.hard_max, p.soft_max;

    const Eigen::MatrixXd CA = C * p.A;
    const Eigen::MatrixXd CB = C * p.B;
    const Eigen::VectorXd has_lower = lower.array().isFinite().cast<double>();
    const Eigen::VectorXd has_upper = upper.array().isFinite().cast<double>();
    lower = (has_lower.array() > 0.0).select(lower, 0.0);
    upper = (has_upper.array() > 0.0).select(upper, 0.0);

    const Eigen::VectorXd CA_s0 = CA * p.s0;
    const Eigen::VectorXd first_lower = (has_lower.array() > 0.0).select(lower - CA_s0, 0.0);
    const Eigen::VectorXd first_upper = (has_upper.array() > 0.0).select(upper - CA_s0, 0.0);
    const Eigen::VectorXd quadratic =
        Eigen::VectorXd::Constant(size_.soft, 2.0 * QUADRATIC_SLACK_WEIGHT);

    for (int k = 0; k < N; ++k)
    {
        if (k > 0)
        {
            d_ocp_qp_set_C(k, data(CA), qp);
        }
        d_ocp_qp_set_D(k, data(CB), qp);
        d_ocp_qp_set_lg(k, data(k == 0 ? first_lower : lower), qp);
        d_ocp_qp_set_ug(k, data(k == 0 ? first_upper : upper), qp);
        d_ocp_qp_set_lg_mask(k, data(has_lower), qp);
        d_ocp_qp_set_ug_mask(k, data(has_upper), qp);
        d_ocp_qp_set_Zl(k, data(quadratic), qp);
        d_ocp_qp_set_Zu(k, data(quadratic), qp);
        d_ocp_qp_set_zl(k, data(p.soft_weight), qp);
        d_ocp_qp_set_zu(k, data(p.soft_weight), qp);
    }

    const auto start = std::chrono::steady_clock::now();
    d_ocp_qp_ipm_solve(qp, &hpipm_->solution, &hpipm_->options, &hpipm_->workspace);
    result.solve_time =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

    int hpipm_status = 0;  // 0 solved, 1 too many iterations, 2 step too small, 3 NaN
    double stationarity = 0.0;
    double equality = 0.0;
    double inequality = 0.0;
    double complementarity = 0.0;
    d_ocp_qp_ipm_get_status(&hpipm_->workspace, &hpipm_status);
    d_ocp_qp_ipm_get_iter(&hpipm_->workspace, &result.iterations);
    d_ocp_qp_ipm_get_max_res_stat(&hpipm_->workspace, &stationarity);
    d_ocp_qp_ipm_get_max_res_eq(&hpipm_->workspace, &equality);
    d_ocp_qp_ipm_get_max_res_ineq(&hpipm_->workspace, &inequality);
    d_ocp_qp_ipm_get_max_res_comp(&hpipm_->workspace, &complementarity);
    result.max_residual = std::max({stationarity, equality, inequality, complementarity});

    Eigen::VectorXd u(size_.inputs);
    for (int k = 0; k < N; ++k)
    {
        d_ocp_qp_sol_get_u(k, &hpipm_->solution, u.data());
        result.u.row(k) = u.transpose();
    }

    if (!result.u.allFinite() || !respects_hard_limits(p, result.u))
    {
        result.status = SolverStatus::FAILED;
    }
    else if (hpipm_status == 0)
    {
        result.status = SolverStatus::SOLVED;
    }
    else if ((hpipm_status == 1 || hpipm_status == 2) && result.max_residual < ACCEPTED_RESIDUAL)
    {
        result.status = SolverStatus::INACCURATE;
    }
    return result;
}

}  // namespace self_righting
