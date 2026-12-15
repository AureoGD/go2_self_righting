// Reads test/data/mpc_problems.txt: MPC problems of the Python modes
#pragma once

#include "self_righting_core/mpc_solver.hpp"
#include "test_data.hpp"

namespace self_righting
{

inline Eigen::MatrixXd read_matrix(std::istream & in, int rows, int cols)
{
    Eigen::MatrixXd m(rows, cols);
    std::string number;  // "in >> double" does not read inf
    for (int r = 0; r < rows; ++r)
    {
        for (int c = 0; c < cols; ++c)
        {
            in >> number;
            m(r, c) = std::stod(number);
        }
    }
    return m;
}

struct RecordedProblem
{
    std::string name;  // mode_step
    MpcSize size;
    MpcProblem problem;
    Eigen::MatrixXd u;  // solution in Python
};

inline RecordedProblem read_problem(std::istream & in)
{
    RecordedProblem recorded;
    MpcSize & size = recorded.size;
    MpcProblem & p = recorded.problem;
    int outputs = 0;
    in >> recorded.name >> size.horizon >> size.states >> size.inputs >> size.hard >> size.soft >>
        outputs;

    p.A = read_matrix(in, size.states, size.states);
    p.B = read_matrix(in, size.states, size.inputs);
    p.s0 = read_matrix(in, size.states, 1);
    p.Cy = read_matrix(in, outputs, size.states);
    p.ref = read_matrix(in, size.horizon, outputs);
    for (int k = 0; k < size.horizon; ++k)
    {
        p.Q.push_back(read_matrix(in, outputs, outputs));
        p.R.push_back(read_matrix(in, size.inputs, size.inputs));
    }
    p.C_hard = read_matrix(in, size.hard, size.states);
    p.hard_min = read_matrix(in, size.hard, 1);
    p.hard_max = read_matrix(in, size.hard, 1);
    p.C_soft = read_matrix(in, size.soft, size.states);
    p.soft_min = read_matrix(in, size.soft, 1);
    p.soft_max = read_matrix(in, size.soft, 1);
    p.soft_weight = read_matrix(in, size.soft, 1);
    recorded.u = read_matrix(in, size.horizon, size.inputs);
    return recorded;
}

}  // namespace self_righting
