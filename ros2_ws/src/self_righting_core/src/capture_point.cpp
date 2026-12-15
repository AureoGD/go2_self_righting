#include "self_righting_core/capture_point.hpp"

#include <algorithm>
#include <cmath>

namespace self_righting
{

namespace
{

constexpr double GRAVITY = 9.81;
constexpr double CP_MARGIN = 0.01;    // m
constexpr double COM_MARGIN = 0.001;  // m

}  // namespace

bool CapturePoint::update(
    const Eigen::Vector3d & front_shoulder, const Eigen::Vector3d & rear_shoulder,
    const Eigen::Vector3d & com, const Eigen::Vector3d & com_velocity)
{
    // Horizontal normal of the line between the shoulders
    const Eigen::Vector3d line = rear_shoulder - front_shoulder;
    Eigen::Vector3d normal(line.y(), -line.x(), 0.0);
    if (normal.norm() < 1e-3)
    {
        return false;
    }
    normal_ = normal.normalized();
    if (side_ == Side::CCW)
    {
        normal_ = -normal_;
    }

    const Eigen::Vector3d middle = 0.5 * (front_shoulder + rear_shoulder);
    omega_0_ = std::sqrt(GRAVITY / std::max(com.z() - middle.z(), 1e-6));
    lower_bound_ = CP_MARGIN + normal_.dot(middle);

    // The first step never counts as a crossing.
    if (started_)
    {
        const Eigen::Vector3d cp = com + com_velocity / omega_0_;
        cp_crossed_ = cp_crossed_ || normal_.dot(cp - middle) >= CP_MARGIN;
        com_crossed_ = com_crossed_ || normal_.dot(com - middle) >= COM_MARGIN;
    }
    started_ = true;
    return true;
}

}  // namespace self_righting
