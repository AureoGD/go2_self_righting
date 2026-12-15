#pragma once

#include <Eigen/Dense>

namespace self_righting
{

struct PseudoInverse
{
    Eigen::MatrixXd matrix;
    int rank;
};

// Moore-Penrose inverse. Singular values below tolerance * (the largest one)
// count as zero.
inline PseudoInverse pseudo_inverse(const Eigen::MatrixXd & m, double tolerance = 1e-10)
{
    const Eigen::JacobiSVD<Eigen::MatrixXd> svd(m, Eigen::ComputeThinU | Eigen::ComputeThinV);
    const Eigen::VectorXd & s = svd.singularValues();  // decreasing

    int rank = 0;
    while (rank < s.size() && s[rank] > tolerance * s[0])
    {
        ++rank;
    }
    return {
        svd.matrixV().leftCols(rank) * s.head(rank).cwiseInverse().asDiagonal() *
            svd.matrixU().leftCols(rank).transpose(),
        rank};
}

}  // namespace self_righting
