#include "self_righting_core/constraints.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace self_righting
{

namespace
{

// Corners of the convex hull, counter-clockwise (monotone chain)
std::vector<Eigen::Vector2d> convex_hull(const Points & contacts)
{
    std::vector<Eigen::Vector2d> points;
    for (const Eigen::Vector3d & contact : contacts)
    {
        points.push_back(contact.head<2>());
    }
    std::sort(points.begin(), points.end(), [](const auto & a, const auto & b) {
        return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
    });

    const auto turns_left = [](const auto & a, const auto & b, const auto & c) {
        const Eigen::Vector2d u = b - a;
        const Eigen::Vector2d v = c - b;
        return u.x() * v.y() - u.y() * v.x() > 1e-12;
    };

    std::vector<Eigen::Vector2d> hull;
    for (int pass = 0; pass < 2; ++pass)  // lower side, then upper side
    {
        const std::size_t start = hull.size();
        for (const Eigen::Vector2d & point : points)
        {
            while (hull.size() >= start + 2 &&
                   !turns_left(hull[hull.size() - 2], hull.back(), point))
            {
                hull.pop_back();
            }
            hull.push_back(point);
        }
        hull.pop_back();  // it is the first point of the other side
        std::reverse(points.begin(), points.end());
    }
    return hull;
}

}  // namespace

bool support_polygon(const Points & contacts, HalfPlanes & polygon)
{
    const std::vector<Eigen::Vector2d> hull = convex_hull(contacts);
    if (hull.size() < 3)
    {
        return false;
    }

    polygon.A.setZero(contacts.size(), 2);
    polygon.b.setConstant(contacts.size(), std::numeric_limits<double>::infinity());
    for (std::size_t i = 0; i < hull.size(); ++i)
    {
        const Eigen::Vector2d edge = hull[(i + 1) % hull.size()] - hull[i];
        const Eigen::Vector2d outwards = Eigen::Vector2d(edge.y(), -edge.x()).normalized();
        polygon.A.row(i) = outwards;
        polygon.b[i] = outwards.dot(hull[i]);
    }
    return true;
}

bool support_hexagon(const Points & contacts, HalfPlanes & hexagon)
{
    HalfPlanes polygon;
    if (!support_polygon(contacts, polygon))
    {
        return false;
    }
    const int edges = static_cast<int>((polygon.b.array() < 1e9).count());

    // The largest circle touches 3 edges: A * center + radius = b. With so few
    // edges it is enough to try every group of 3.
    Eigen::Vector3d best(0.0, 0.0, -1.0);  // x, y, radius
    for (int i = 0; i < edges; ++i)
    {
        for (int j = i + 1; j < edges; ++j)
        {
            for (int k = j + 1; k < edges; ++k)
            {
                Eigen::Matrix3d system;
                system << polygon.A.row(i), 1.0, polygon.A.row(j), 1.0, polygon.A.row(k), 1.0;
                const Eigen::FullPivLU<Eigen::Matrix3d> lu(system);
                if (!lu.isInvertible())
                {
                    continue;
                }
                const Eigen::Vector3d circle =
                    lu.solve(Eigen::Vector3d(polygon.b[i], polygon.b[j], polygon.b[k]));

                const bool inside =
                    ((polygon.A * circle.head<2>()).array() + circle.z() <= polygon.b.array() + 1e-9)
                        .all();
                if (inside && circle.z() > best.z())
                {
                    best = circle;
                }
            }
        }
    }
    if (best.z() < 0.0)
    {
        return false;
    }

    hexagon.A.resize(6, 2);
    for (int i = 0; i < 6; ++i)
    {
        hexagon.A.row(i) << std::cos(i * M_PI / 3.0), std::sin(i * M_PI / 3.0);
    }
    hexagon.b = (hexagon.A * best.head<2>()).array() + best.z();
    return true;
}

std::vector<ContactFrame> contact_frames(const Points & contacts, const Eigen::Vector3d & forward)
{
    const std::size_t count = contacts.size();
    std::vector<ContactFrame> frames(count);

    for (std::size_t i = 0; i < count; ++i)
    {
        const Eigen::Vector3d & p0 = contacts[i];
        const Eigen::Vector3d & p1 = contacts[(i + 1) % count];
        const Eigen::Vector3d & p2 = contacts[(i + 2) % count];

        Eigen::Vector3d normal = (p1 - p0).cross(p2 - p0);
        if (normal.norm() < 1e-10)  // contacts on a line: assume flat ground
        {
            frames[i] = {Eigen::Vector3d::UnitZ(), Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY()};
            continue;
        }
        normal.normalize();
        if (normal.z() < 0.0)
        {
            normal = -normal;
        }

        Eigen::Vector3d tangent = forward - forward.dot(normal) * normal;
        if (tangent.norm() < 1e-10)
        {
            tangent = Eigen::Vector3d::UnitZ().cross(normal);
        }
        tangent.normalize();
        frames[i] = {normal, tangent, normal.cross(tangent)};
    }
    return frames;
}

Eigen::Matrix<double, 5, 3> friction_pyramid(const ContactFrame & frame, double mu)
{
    Eigen::Matrix<double, 5, 3> C;
    C.row(0) = frame.tangent_1 - mu * frame.normal;
    C.row(1) = frame.tangent_2 - mu * frame.normal;
    C.row(2) = frame.tangent_2 + mu * frame.normal;
    C.row(3) = frame.tangent_1 + mu * frame.normal;
    C.row(4) = frame.normal;
    return C;
}

ClosestPoints closest_points(
    const Eigen::Vector3d & a0, const Eigen::Vector3d & a1,
    const Eigen::Vector3d & b0, const Eigen::Vector3d & b1)
{
    // Points a0 + s * da and b0 + t * db, with s and t between 0 and 1
    const Eigen::Vector3d da = a1 - a0;
    const Eigen::Vector3d db = b1 - b0;
    const Eigen::Vector3d r = a0 - b0;

    const double aa = da.dot(da);
    const double bb = db.dot(db);
    const double ab = da.dot(db);
    const double ar = da.dot(r);
    const double br = db.dot(r);

    const double denominator = aa * bb - ab * ab;  // zero for parallel segments
    double s = 0.0;
    if (denominator != 0.0)
    {
        s = std::clamp((ab * br - ar * bb) / denominator, 0.0, 1.0);
    }

    double t = (ab * s + br) / bb;
    if (t < 0.0)
    {
        t = 0.0;
        s = std::clamp(-ar / aa, 0.0, 1.0);
    }
    else if (t > 1.0)
    {
        t = 1.0;
        s = std::clamp((ab - ar) / aa, 0.0, 1.0);
    }

    ClosestPoints result;
    result.on_a = a0 + s * da;
    result.on_b = b0 + t * db;
    const Eigen::Vector3d difference = result.on_a - result.on_b;
    result.distance = difference.norm();
    result.normal = Eigen::Vector3d::UnitZ();  // used if the segments touch
    if (result.distance > 1e-6)
    {
        result.normal = difference / result.distance;
    }
    return result;
}

CalfDistances calf_distances(const RobotModel & model)
{
    CalfDistances result;
    result.jacobian.setZero();

    int row = 0;
    for (std::size_t i = 0; i < LEGS.size(); ++i)
    {
        for (std::size_t j = i + 1; j < LEGS.size(); ++j)
        {
            const Leg a = LEGS[i];
            const Leg b = LEGS[j];
            const ClosestPoints points = closest_points(
                model.position(a, Part::CALF), model.position(a, Part::FOOT),
                model.position(b, Part::CALF), model.position(b, Part::FOOT));

            result.jacobian.block<1, 3>(row, 3 * a) =
                points.normal.transpose() * model.calf_point_jacobian(a, points.on_a);
            result.jacobian.block<1, 3>(row, 3 * b) =
                -points.normal.transpose() * model.calf_point_jacobian(b, points.on_b);
            result.distance[row] = points.distance;
            ++row;
        }
    }
    return result;
}

}  // namespace self_righting
