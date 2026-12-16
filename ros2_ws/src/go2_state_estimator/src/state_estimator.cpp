#include "go2_state_estimator/state_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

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

void StateEstimator::update_base(const SensorData & sensors, double dt)
{
    // Height: the lowest point is on the floor
    std::vector<Eigen::Vector3d> points;
    points.reserve(shape_.size());
    double lowest = std::numeric_limits<double>::infinity();
    for (const Disc & disc : shape_)
    {
        const pinocchio::SE3 & pose = data_.oMi[bodies_[disc.body]];
        points.push_back(lowest_point(disc, pose.rotation(), pose.translation()));
        lowest = std::min(lowest, points.back().z());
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
        if (points[i].z() - lowest < FLOOR_DISTANCE)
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
    state_.base_position.z() = -lowest;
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
            calf.act(FOOT_CENTRE) - FOOT_RADIUS * Eigen::Vector3d::UnitZ();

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
        const double force = damped.ldlt().solve(jacobian * missing).z();

        foot_forces_[leg] += dt / (dt + FORCE_FILTER) * (force - foot_forces_[leg]);

        // The knee or the thigh on the floor also change the torques: the foot
        // must be near the floor too.
        const bool near_floor = state_.base_position.z() + foot.z() < FOOT_DISTANCE;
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
