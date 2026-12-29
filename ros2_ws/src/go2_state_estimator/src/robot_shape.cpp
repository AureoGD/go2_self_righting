#include "go2_state_estimator/robot_shape.hpp"

#include <cmath>

#include "self_righting_core/types.hpp"

namespace self_righting
{

namespace
{

void add_box(std::vector<Disc> & shape, int body, const Eigen::Vector3d & centre,
    const Eigen::Vector3d & half_size)
{
    for (const double x : {-1.0, 1.0})
    {
        for (const double y : {-1.0, 1.0})
        {
            for (const double z : {-1.0, 1.0})
            {
                const Eigen::Vector3d corner = half_size.cwiseProduct(Eigen::Vector3d(x, y, z));
                shape.push_back({body, centre + corner, Eigen::Vector3d::UnitZ(), 0.0, 0.0});
            }
        }
    }
}

void add_cylinder(std::vector<Disc> & shape, int body, const Eigen::Vector3d & centre,
    const Eigen::Vector3d & axis, double radius, double half_length)
{
    for (const double end : {-half_length, half_length})
    {
        shape.push_back({body, centre + end * axis, axis, radius, 0.0});
    }
}

void add_sphere(std::vector<Disc> & shape, int body, const Eigen::Vector3d & centre, double radius)
{
    shape.push_back({body, centre, Eigen::Vector3d::UnitZ(), 0.0, radius});
}

// z axis turned around y
Eigen::Vector3d tilted(double angle)
{
    return {std::sin(angle), 0.0, std::cos(angle)};
}

}  // namespace

std::vector<Disc> go2_shape()
{
    const Eigen::Vector3d y = Eigen::Vector3d::UnitY();
    const Eigen::Vector3d z = Eigen::Vector3d::UnitZ();

    std::vector<Disc> shape;
    add_box(shape, 0, Eigen::Vector3d::Zero(), {0.125, 0.04675, 0.057});
    add_cylinder(shape, 0, {0.285, 0.0, 0.01}, z, 0.05, 0.045);
    add_sphere(shape, 0, {0.293, 0.0, -0.06}, 0.047);
    add_cylinder(shape, 0, {0.22, 0.0, 0.085}, z, 0.02, 0.0025);  // top of the head

    for (const Leg leg : LEGS)
    {
        const int hip = 1 + 3 * leg;
        const double side = leg == FR || leg == RR ? -1.0 : 1.0;
        add_cylinder(shape, hip, {0.0, 0.08 * side, 0.0}, y, 0.046, 0.02);
        add_box(shape, hip + 1, {0.0, 0.0, -0.1065}, {0.017, 0.01225, 0.1065});
        add_cylinder(shape, hip + 2, {0.01, 0.0, -0.06}, tilted(-0.2), 0.013, 0.06);
        add_cylinder(shape, hip + 2, {0.02, 0.0, -0.148}, tilted(0.05), 0.011, 0.0325);
        add_sphere(shape, hip + 2, FOOT_CENTRE, FOOT_RADIUS);
    }
    return shape;
}

Eigen::Vector3d lowest_point(
    const Disc & disc, const Eigen::Matrix3d & rotation, const Eigen::Vector3d & position,
    const Eigen::Vector3d & up)
{
    Eigen::Vector3d point = position + rotation * disc.centre - disc.edge * up;
    if (disc.radius > 0.0)
    {
        // Steepest way down inside the disc. A disc parallel to the floor has none.
        const Eigen::Vector3d normal = rotation * disc.normal;
        const Eigen::Vector3d down = normal.dot(up) * normal - up;
        const double length = down.norm();
        if (length > 1e-3)
        {
            point += disc.radius / length * down;
        }
    }
    return point;
}

}  // namespace self_righting
