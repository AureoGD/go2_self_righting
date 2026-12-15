#include "self_righting_core/swing_planner.hpp"

#include <algorithm>
#include <cmath>

#include "self_righting_core/references.hpp"

namespace self_righting
{

namespace
{

constexpr double FOOT_DISTANCE = 0.30;  // m, from the shoulder to the end of the path
constexpr double REAR_HEIGHT = 0.30;    // m, middle of the rear path above the shoulder
constexpr double LOOKAHEAD = 0.10;      // m, reference ahead of the foot

// Where a foot lands: away from the line between the shoulders, on the plane
// of the contacts, on the same side as the leg that is on the ground.
Eigen::Vector3d landing_point(
    const Eigen::Vector3d & normal, const Eigen::Vector3d & shoulder_line,
    const Eigen::Vector3d & shoulder, const Eigen::Vector3d & foot_on_ground)
{
    Eigen::Vector3d direction = normal.cross(shoulder_line).normalized();
    if (direction.dot(foot_on_ground - shoulder) < 0.0)
    {
        direction = -direction;
    }
    return shoulder + FOOT_DISTANCE * direction;
}

}  // namespace

void SwingPath::start(
    const Eigen::Vector3d & foot, const Eigen::Vector3d & middle, const Eigen::Vector3d & end)
{
    points_[0] = foot;
    points_[1] = foot + lift_ * (middle - foot);
    points_[2] = middle;
    progress_ = 0.0;
    move_end(end);
}

void SwingPath::move_end(const Eigen::Vector3d & end)
{
    const Eigen::Vector3d & middle = points_[2];
    points_[3] = middle + descent_ * (end - middle);
    points_[3].z() = 0.75 * middle.z();  // assumes that the ground is at z = 0
    points_[4] = end;
}

Eigen::MatrixX3d SwingPath::sample(const Eigen::Vector3d & foot, int horizon, double dt)
{
    // Horizontal progress of the foot from the start to the end. It never goes back.
    const Eigen::Vector2d path = (points_[4] - points_[0]).head<2>();
    const double length = path.norm();
    if (length < 1e-6)
    {
        progress_ = 1.0;
    }
    else
    {
        const double travelled = path.dot((foot - points_[0]).head<2>()) / length;
        progress_ = std::max(progress_, std::clamp((travelled + LOOKAHEAD) / length, 0.0, 1.0));
    }

    const double last = std::min(1.0, progress_ + horizon * dt);
    Eigen::MatrixX3d reference(horizon, 3);
    for (int k = 0; k < horizon; ++k)
    {
        const double t = progress_ + (last - progress_) * k / (horizon - 1);
        const double u = 1.0 - t;
        reference.row(k) = u * u * u * u * points_[0] + 4.0 * u * u * u * t * points_[1] +
                           6.0 * u * u * t * t * points_[2] + 4.0 * u * t * t * t * points_[3] +
                           t * t * t * t * points_[4];
    }
    return reference;
}

void SwingPlanner::update(
    const Points & contacts, const Eigen::Vector3d & front_foot, const Eigen::Vector3d & rear_foot)
{
    const Eigen::Vector3d & front_shoulder = contacts[1];
    const Eigen::Vector3d & rear_shoulder = contacts[2];
    const Eigen::Vector3d shoulder_line = (rear_shoulder - front_shoulder).normalized();

    const Eigen::Vector3d front_end = landing_point(
        plane_normal({contacts[0], contacts[1], contacts[2]}), shoulder_line, front_shoulder,
        contacts[0]);
    const Eigen::Vector3d rear_end = landing_point(
        plane_normal({contacts[1], contacts[2], contacts[3]}), shoulder_line, rear_shoulder,
        contacts[3]);

    if (!started_)
    {
        started_ = true;
        front_.start(front_foot, 0.5 * (front_foot + front_end), front_end);
        rear_.start(
            rear_foot,
            rear_shoulder + 0.5 * shoulder_line + REAR_HEIGHT * Eigen::Vector3d::UnitZ(), rear_end);
    }
    else
    {
        front_.move_end(front_end);
        rear_.move_end(rear_end);
    }

    front_reference_ = front_.sample(front_foot, horizon_, dt_);
    rear_reference_ = rear_.sample(rear_foot, horizon_, dt_);
    front_error_ = front_end - front_foot;
    rear_error_ = rear_end - rear_foot;
}

}  // namespace self_righting
