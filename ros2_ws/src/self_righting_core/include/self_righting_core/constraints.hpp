#pragma once

#include <vector>

#include "self_righting_core/robot_model.hpp"
#include "self_righting_core/types.hpp"

namespace self_righting
{

// ---------------------------------------------------------------- CoM and CP

// Region A * [x, y] <= b of the horizontal plane
struct HalfPlanes
{
    Eigen::Matrix<double, Eigen::Dynamic, 2> A;
    Eigen::VectorXd b;
};

// Convex hull of the contacts seen from above. It always has one row per
// contact, so that the QP keeps its size: the unused rows are 0 <= inf.
// Returns false if the contacts are on a line.
[[nodiscard]] bool support_polygon(const Points & contacts, HalfPlanes & polygon);

// Regular hexagon around the largest circle that fits in the support polygon.
[[nodiscard]] bool support_hexagon(const Points & contacts, HalfPlanes & hexagon);

// ------------------------------------------------------------ Contact forces

struct ContactFrame
{
    Eigen::Vector3d normal;  // points up
    Eigen::Vector3d tangent_1;
    Eigen::Vector3d tangent_2;
};

// One frame per contact. Contact i uses the plane through the contacts i, i+1
// and i+2, so their order matters. tangent_1 follows `forward`.
std::vector<ContactFrame> contact_frames(
    const Points & contacts, const Eigen::Vector3d & forward = Eigen::Vector3d::UnitX());

// Friction pyramid C * force, with rows
//     t1 - mu n <= 0,  t2 - mu n <= 0,  t2 + mu n >= 0,  t1 + mu n >= 0,  n
// The last row is the normal force, whose limits depend on the mode.
Eigen::Matrix<double, 5, 3> friction_pyramid(const ContactFrame & frame, double mu);

// ---------------------------------------------------------------- Collisions

// Shortest distance between the segments a0-a1 and b0-b1
struct ClosestPoints
{
    Eigen::Vector3d on_a;
    Eigen::Vector3d on_b;
    Eigen::Vector3d normal;  // from b to a
    double distance;
};

ClosestPoints closest_points(
    const Eigen::Vector3d & a0, const Eigen::Vector3d & a1,
    const Eigen::Vector3d & b0, const Eigen::Vector3d & b1);

// Distance between the calves of the 6 pairs of legs. To keep a distance:
//     distance + jacobian * (q_next - q) >= minimum
struct CalfDistances
{
    Eigen::Matrix<double, 6, 12> jacobian;
    Eigen::Matrix<double, 6, 1> distance;
};

// Two calves of 2.5 cm radius, with 5 cm between them
constexpr double MIN_CALF_DISTANCE = 0.10;  // m

CalfDistances calf_distances(const RobotModel & model);

}  // namespace self_righting
