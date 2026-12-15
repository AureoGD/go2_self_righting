#pragma once

#include "self_righting_core/types.hpp"

namespace self_righting
{

// Normal of the plane that best fits the points (3 or more). It points up.
Eigen::Vector3d plane_normal(const Points & points);

// Robot standing on a plane with this normal, keeping its present yaw. Between
// the two equal quaternions q and -q, it returns the one closest to `current`.
Eigen::Quaterniond orientation_reference(
    const Eigen::Quaterniond & current,
    const Eigen::Vector3d & normal = Eigen::Vector3d::UnitZ());

}  // namespace self_righting
