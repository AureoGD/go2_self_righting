#include "self_righting_core/references.hpp"

#include <cmath>

namespace self_righting
{

Eigen::Vector3d plane_normal(const Points & points)
{
    Eigen::MatrixXd centered(3, points.size());
    for (std::size_t i = 0; i < points.size(); ++i)
    {
        centered.col(i) = points[i];
    }
    centered.colwise() -= centered.rowwise().mean().eval();

    // Direction in which the points spread the least
    const Eigen::JacobiSVD<Eigen::MatrixXd> svd(centered, Eigen::ComputeFullU);
    const Eigen::Vector3d normal = svd.matrixU().col(2);
    return normal.z() < 0.0 ? Eigen::Vector3d(-normal) : normal;
}

Eigen::Quaterniond orientation_reference(
    const Eigen::Quaterniond & current, const Eigen::Vector3d & normal)
{
    const Eigen::Matrix3d rotation = current.toRotationMatrix();
    const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
    const Eigen::Vector3d forward(std::cos(yaw), std::sin(yaw), 0.0);

    Eigen::Matrix3d reference;
    reference.col(2) = normal.normalized();
    reference.col(1) = reference.col(2).cross(forward).normalized();
    reference.col(0) = reference.col(1).cross(reference.col(2));

    Eigen::Quaterniond q(reference);
    if (q.dot(current) < 0.0)
    {
        q.coeffs() = -q.coeffs();
    }
    return q;
}

}  // namespace self_righting
