#pragma once

#include <vector>

#include <Eigen/Dense>

namespace self_righting
{

// A disc with rounded edge. It describes every shape that can touch the floor:
//   corner of a box: no radius;  sphere: only edge;  end of a cylinder: only radius
struct Disc
{
    int body;  // 0: base, then 1 + 3 * leg + (0 hip, 1 thigh, 2 calf)
    Eigen::Vector3d centre;
    Eigen::Vector3d normal;
    double radius;
    double edge;
};

// The collision shapes of the Go2, the same as in the simulator (go2.xml)
std::vector<Disc> go2_shape();

// Lowest point of the disc (world axes), for a body with this pose: the point
// farthest along -up, where up is the normal of the floor
Eigen::Vector3d lowest_point(
    const Disc & disc, const Eigen::Matrix3d & rotation, const Eigen::Vector3d & position,
    const Eigen::Vector3d & up = Eigen::Vector3d::UnitZ());

constexpr double FOOT_RADIUS = 0.022;             // m
const Eigen::Vector3d FOOT_CENTRE(-0.002, 0.0, -0.213);  // in the calf

}  // namespace self_righting
