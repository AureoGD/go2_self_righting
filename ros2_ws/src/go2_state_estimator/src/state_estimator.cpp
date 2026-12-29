#include "go2_state_estimator/state_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace self_righting
{

namespace
{

const Eigen::Vector3d IMU_POSITION(-0.02557, 0.0, 0.04232);  // m, in the base
const Eigen::Vector3d GRAVITY(0.0, 0.0, -9.81);

// Velocity filter
constexpr double FLOOR_DISTANCE = 0.015;      // m, points this close to the lowest may touch the floor
constexpr double SLIDING_VELOCITY = 0.1;      // m/s, points that seem to move faster count less
constexpr double ACCELERATION_NOISE = 2.0;    // m/s^2
constexpr double CONTACT_NOISE = 0.05;        // m/s, velocity of a point on the floor
constexpr double FIRST_VARIANCE = 1.0;        // (m/s)^2
constexpr double SAMPLE_PERIOD = 0.002;       // s, to which the two noises refer

// Feet
constexpr double CONTACT_FORCE = 15.0;     // N, above it the foot has landed
constexpr double NO_CONTACT_FORCE = 8.0;   // N, below it the foot has left
// m, higher than this it cannot touch the floor. Not smaller: the height has
// some cm of error if the shape of the robot is not exact (3 cm made Roll fail).
constexpr double FOOT_DISTANCE = 0.08;
constexpr double FORCE_FILTER = 0.005;     // s, time constant
constexpr double JOINT_DAMPING = 0.1;      // Nm s/rad
constexpr double FORCE_DAMPING = 1e-3;     // m^2, for legs close to a singular position

// Floor plane: the face of the robot's convex hull under the CoM
constexpr int PLANE_CANDIDATES = 12;       // lowest points tried as corners of that face
constexpr double SUPPORT_TOLERANCE = 0.005;  // m, points this far below a face still allow it
constexpr double MIN_FACE_AREA = 0.002;    // m^2, smaller triangles give no normal
constexpr double FIT_DISTANCE = 0.02;      // m, points this close to the face are refitted
constexpr double MIN_SPREAD = 0.02;        // m, RMS width of the refitted points across their line
const double MAX_SLOPE = std::cos(35.0 * M_PI / 180.0);  // cosine, steeper faces are not the floor
constexpr double PLANE_FILTER = 0.1;       // s, time constant
constexpr double PLANE_SPEED = 0.3;        // m/s, the plane changes only below this speed of the base
constexpr double PLANE_ROTATION = 1.0;     // rad/s, and this rotation

}  // namespace

StateEstimator::StateEstimator(const std::string & urdf_path) : shape_(go2_shape())
{
    pinocchio::urdf::buildModel(urdf_path, pinocchio::JointModelFreeFlyer(), model_);
    if (model_.nq != 19 || model_.nv != 18)
    {
        throw std::runtime_error("Expected a floating base and 12 joints in " + urdf_path);
    }
    model_.gravity.setZero();
    data_ = pinocchio::Data(model_);
    q_ = pinocchio::neutral(model_);
    v_ = Eigen::VectorXd::Zero(model_.nv);
    a_ = Eigen::VectorXd::Zero(model_.nv);

    const std::array<std::string, 4> leg_names = {"FR", "FL", "RR", "RL"};
    const std::array<std::string, 3> joint_names = {"_hip_joint", "_thigh_joint", "_calf_joint"};
    bodies_[0] = 1;  // the floating base
    for (const Leg leg : LEGS)
    {
        for (std::size_t joint = 0; joint < 3; ++joint)
        {
            const std::string name = leg_names[leg] + joint_names[joint];
            if (!model_.existJointName(name))
            {
                throw std::runtime_error("Joint " + name + " not found in " + urdf_path);
            }
            bodies_[1 + 3 * leg + joint] = model_.getJointId(name);
        }
        // Pinocchio keeps the 3 joints of a leg together, in hip-thigh-calf order
        q_index_[leg] = model_.joints[bodies_[1 + 3 * leg]].idx_q();
        v_index_[leg] = model_.joints[bodies_[1 + 3 * leg]].idx_v();
    }
}

void StateEstimator::reset()
{
    state_ = RobotState();
    foot_forces_.fill(0.0);
    imu_velocity_.reset();
    normal_ = Eigen::Vector3d::UnitZ();
}

const RobotState & StateEstimator::update(const SensorData & sensors, double dt)
{
    // q and -q are the same orientation. Keep the sign continuous, because the
    // MPC compares the quaternion with a reference of some steps before.
    Eigen::Quaterniond orientation = sensors.orientation.normalized();
    if (imu_velocity_ && orientation.dot(state_.orientation) < 0.0)
    {
        orientation.coeffs() *= -1.0;
    }
    state_.orientation = orientation;
    state_.angular_velocity = orientation * sensors.gyroscope;
    state_.q = sensors.q;
    state_.dq = sensors.dq;
    state_.torque = sensors.torque;

    update_kinematics(sensors);
    update_base(sensors, dt);
    update_feet(sensors, dt);
    return state_;
}

// Places all bodies with the base at the origin and without linear velocity
void StateEstimator::update_kinematics(const SensorData & sensors)
{
    q_.segment<4>(3) = state_.orientation.coeffs();
    v_.segment<3>(3) = sensors.gyroscope;
    for (const Leg leg : LEGS)
    {
        q_.segment<3>(q_index_[leg]) = sensors.q.segment<3>(3 * leg);
        v_.segment<3>(v_index_[leg]) = sensors.dq.segment<3>(3 * leg);
    }
    pinocchio::forwardKinematics(model_, data_, q_, v_);
}

// The robot rests on the face of its convex hull that is
// under the CoM. Of the lowest points, every triangle with all the points above
// it is a supporting face; the floor is the one highest under the CoM. Then the
// plane is refitted through all the points near that face.
void StateEstimator::update_plane(double dt)
{
    if (state_.base_velocity.norm() > PLANE_SPEED || state_.angular_velocity.norm() > PLANE_ROTATION)
    {
        return;  // the robot rolls or falls: its lowest face need not be on the floor
    }
    std::vector<Eigen::Vector3d> points;
    points.reserve(shape_.size());
    for (const Disc & disc : shape_)
    {
        const pinocchio::SE3 & pose = data_.oMi[bodies_[disc.body]];
        points.push_back(lowest_point(disc, pose.rotation(), pose.translation(), normal_));
    }
    std::vector<int> order(points.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = static_cast<int>(i);
    const int candidates = std::min<int>(PLANE_CANDIDATES, static_cast<int>(points.size()));
    std::partial_sort(order.begin(), order.begin() + candidates, order.end(),
                      [&](int a, int b) { return normal_.dot(points[a]) < normal_.dot(points[b]); });
    const Eigen::Vector3d com = pinocchio::centerOfMass(model_, data_, q_);

    Eigen::Vector3d best_normal = Eigen::Vector3d::Zero();
    Eigen::Vector3d best_point = Eigen::Vector3d::Zero();
    double best_height = -std::numeric_limits<double>::infinity();
    for (int i = 0; i < candidates; ++i)
        for (int j = i + 1; j < candidates; ++j)
            for (int k = j + 1; k < candidates; ++k)
            {
                const Eigen::Vector3d & a = points[order[i]];
                Eigen::Vector3d n = (points[order[j]] - a).cross(points[order[k]] - a);
                if (0.5 * n.norm() < MIN_FACE_AREA) continue;
                n.normalize();
                if (n.z() < 0.0) n = -n;
                if (n.z() < MAX_SLOPE) continue;
                bool supports = true;
                for (const Eigen::Vector3d & p : points)
                {
                    if (n.dot(p - a) < -SUPPORT_TOLERANCE) { supports = false; break; }
                }
                if (!supports) continue;
                // Height of this plane under the CoM
                const double height = a.z() - (n.x() * (com.x() - a.x()) + n.y() * (com.y() - a.y())) / n.z();
                if (height > best_height)
                {
                    best_height = height;
                    best_normal = n;
                    best_point = a;
                }
            }
    if (!std::isfinite(best_height)) return;

    // Refit through the points near the face, if they span an area
    std::vector<Eigen::Vector3d> near;
    for (const Eigen::Vector3d & p : points)
    {
        if (std::abs(best_normal.dot(p - best_point)) < FIT_DISTANCE) near.push_back(p);
    }
    Eigen::Vector3d normal = best_normal;
    if (near.size() >= 3)
    {
        Eigen::MatrixXd centered(3, near.size());
        for (std::size_t i = 0; i < near.size(); ++i) centered.col(i) = near[i];
        centered.colwise() -= centered.rowwise().mean().eval();
        const Eigen::JacobiSVD<Eigen::MatrixXd> svd(centered, Eigen::ComputeFullU);
        if (svd.singularValues()[1] / std::sqrt(static_cast<double>(near.size())) > MIN_SPREAD)
        {
            normal = svd.matrixU().col(2);
            if (normal.z() < 0.0) normal = -normal;
        }
    }
    normal_ = (normal_ + dt / (dt + PLANE_FILTER) * (normal - normal_)).normalized();
}

void StateEstimator::update_base(const SensorData & sensors, double dt)
{
    update_plane(dt);

    // Height: the lowest point (along the normal of the floor) is on the floor
    std::vector<Eigen::Vector3d> points;
    points.reserve(shape_.size());
    double lowest = std::numeric_limits<double>::infinity();
    for (const Disc & disc : shape_)
    {
        const pinocchio::SE3 & pose = data_.oMi[bodies_[disc.body]];
        points.push_back(lowest_point(disc, pose.rotation(), pose.translation(), normal_));
        lowest = std::min(lowest, normal_.dot(points.back()));
    }

    // Prediction of the velocity of the IMU, where the accelerometer is
    const Eigen::Vector3d imu_to_base =
        -state_.angular_velocity.cross(state_.orientation * IMU_POSITION);
    if (!imu_velocity_)
    {
        imu_velocity_ = -imu_to_base;  // at rest
        variance_ = FIRST_VARIANCE;
    }
    *imu_velocity_ += dt * (state_.orientation * sensors.accelerometer + GRAVITY);
    variance_ += dt * SAMPLE_PERIOD * ACCELERATION_NOISE * ACCELERATION_NOISE;

    // Each point near the floor gives a velocity of the IMU, if that point does
    // not move. Some of them slide or do not touch: those disagree with the
    // prediction, and have less weight.
    Eigen::Vector3d measured = Eigen::Vector3d::Zero();
    double total_weight = 0.0;
    double best_weight = 0.0;
    for (std::size_t i = 0; i < points.size(); ++i)
    {
        if (normal_.dot(points[i]) - lowest < FLOOR_DISTANCE)
        {
            const pinocchio::JointIndex body = bodies_[shape_[i].body];
            const pinocchio::Motion motion = data_.oMi[body].act(data_.v[body]);
            const Eigen::Vector3d velocity =
                -(motion.linear() + motion.angular().cross(points[i])) - imu_to_base;

            const double tolerance = SLIDING_VELOCITY * SLIDING_VELOCITY + variance_;
            const double weight =
                1.0 / (1.0 + (velocity - *imu_velocity_).squaredNorm() / tolerance);
            measured += weight * velocity;
            total_weight += weight;
            best_weight = std::max(best_weight, weight);
        }
    }
    measured /= total_weight;

    // Correction (Kalman filter)
    const double contact_variance =
        CONTACT_NOISE * CONTACT_NOISE * SAMPLE_PERIOD / dt / best_weight;
    const double gain = variance_ / (variance_ + contact_variance);
    *imu_velocity_ += gain * (measured - *imu_velocity_);
    variance_ *= 1.0 - gain;

    state_.base_velocity = *imu_velocity_ + imu_to_base;
    state_.base_position.head<2>() += dt * state_.base_velocity.head<2>();
    // On the floor, the plane through the origin: normal . (base + lowest point) = 0
    const Eigen::Vector3d & n = normal_;
    state_.base_position.z() =
        (-lowest - n.x() * state_.base_position.x() - n.y() * state_.base_position.y()) / n.z();
}

void StateEstimator::update_feet(const SensorData & sensors, double dt)
{
    // Torque of this motion without contacts. The accelerometer gives the
    // acceleration of the base and gravity together. That of the joints is
    // not measured, and it is neglected.
    const Eigen::Vector3d & omega = sensors.gyroscope;
    a_.head<3>() = sensors.accelerometer - omega.cross(omega.cross(IMU_POSITION));
    pinocchio::rnea(model_, data_, q_, v_, a_);

    for (const Leg leg : LEGS)
    {
        const pinocchio::SE3 & calf = data_.oMi[bodies_[1 + 3 * leg + 2]];
        const Eigen::Vector3d foot =
            calf.act(FOOT_CENTRE) - FOOT_RADIUS * normal_;

        Eigen::Matrix3d jacobian;
        for (int joint = 0; joint < 3; ++joint)
        {
            const pinocchio::SE3 & pose = data_.oMi[bodies_[1 + 3 * leg + joint]];
            const Eigen::Vector3d axis = pose.rotation().col(joint == 0 ? 0 : 1);
            jacobian.col(joint) = axis.cross(foot - pose.translation());
        }

        // torque + jacobian' * force = torque without contact + friction
        const Eigen::Vector3d missing = data_.tau.segment<3>(v_index_[leg]) +
                                        JOINT_DAMPING * sensors.dq.segment<3>(3 * leg) -
                                        sensors.torque.segment<3>(3 * leg);
        const Eigen::Matrix3d damped =
            jacobian * jacobian.transpose() + FORCE_DAMPING * Eigen::Matrix3d::Identity();
        const double force = damped.ldlt().solve(jacobian * missing).dot(normal_);

        foot_forces_[leg] += dt / (dt + FORCE_FILTER) * (force - foot_forces_[leg]);

        // The knee or the thigh on the floor also change the torques: the foot
        // must be near the floor too.
        const bool near_floor = normal_.dot(state_.base_position + foot) < FOOT_DISTANCE;
        if (foot_forces_[leg] > CONTACT_FORCE && near_floor)
        {
            state_.foot_contact[leg] = true;
        }
        else if (foot_forces_[leg] < NO_CONTACT_FORCE || !near_floor)
        {
            state_.foot_contact[leg] = false;
        }
    }
}

}  // namespace self_righting
