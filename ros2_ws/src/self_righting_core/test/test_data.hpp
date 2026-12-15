// Reads the files written by reference/python_rgc_mpc/export_test_data.py
#pragma once

#include <istream>
#include <string>

#include <gtest/gtest.h>

#include "self_righting_core/types.hpp"

namespace self_righting
{

template <int Rows, int Cols>
Eigen::Matrix<double, Rows, Cols> read(std::istream & in)
{
    Eigen::Matrix<double, Rows, Cols> m;
    for (int r = 0; r < Rows; ++r)
    {
        for (int c = 0; c < Cols; ++c)
        {
            in >> m(r, c);
        }
    }
    return m;
}

inline RobotState read_state(std::istream & in)
{
    RobotState state;
    state.base_position = read<3, 1>(in);
    state.base_velocity = read<3, 1>(in);
    state.orientation.coeffs() = read<4, 1>(in);
    state.angular_velocity = read<3, 1>(in);
    state.q = read<12, 1>(in);
    state.dq = read<12, 1>(in);
    return state;
}

inline Points read_points(std::istream & in)
{
    int count = 0;
    in >> count;
    Points points(count);
    for (Eigen::Vector3d & point : points)
    {
        point = read<3, 1>(in);
    }
    return points;
}

constexpr double TOLERANCE = 1e-9;

template <typename A, typename B>
void expect_near(const A & actual, const B & expected, const std::string & what)
{
    EXPECT_LT((actual - expected).cwiseAbs().maxCoeff(), TOLERANCE) << what;
}

}  // namespace self_righting
