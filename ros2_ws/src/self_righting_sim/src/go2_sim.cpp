#include "go2_sim.hpp"

#include <cmath>
#include <stdexcept>

namespace self_righting
{

namespace
{

constexpr double PHYSICS_PERIOD = 0.001;  // s
constexpr int FALL_STEPS = 100;           // of physics
constexpr int SENSOR_STEPS = 2;           // of physics, SENSOR_PERIOD

// Standard deviation of the noise of the sensors. Guesses, to be measured.
constexpr double TILT_NOISE = 0.01;          // rad, constant in a test
constexpr double GYROSCOPE_NOISE = 0.02;     // rad/s
constexpr double GYROSCOPE_BIAS = 0.01;      // rad/s
constexpr double ACCELEROMETER_NOISE = 0.2;  // m/s^2
constexpr double ACCELEROMETER_BIAS = 0.1;   // m/s^2
constexpr double POSITION_NOISE = 0.001;     // rad
constexpr double VELOCITY_NOISE = 0.05;      // rad/s
constexpr double TORQUE_NOISE = 0.3;         // Nm

}  // namespace

Go2Sim::Go2Sim(const std::string & scene, const std::string & urdf, double friction)
: robot_model_(urdf)
{
    char error[1000] = "";
    model_.reset(mj_loadXML(scene.c_str(), nullptr, error, sizeof(error)));
    if (!model_)
    {
        throw std::runtime_error("cannot load " + scene + ": " + error);
    }
    if (model_->nq != 7 + 12 || model_->nu != 12)
    {
        throw std::runtime_error(scene + " must have only the Go2, with 12 motors");
    }

    // The motors are in Unitree order, but the joints may have another one
    for (int motor = 0; motor < 12; ++motor)
    {
        const int joint = model_->actuator_trnid[2 * motor];
        q_index_[motor] = model_->jnt_qposadr[joint];
        v_index_[motor] = model_->jnt_dofadr[joint];
    }

    model_->opt.timestep = PHYSICS_PERIOD;
    if (friction >= 0.0)
    {
        for (int geom = 0; geom < model_->ngeom; ++geom)
        {
            model_->geom_friction[3 * geom] = friction;  // sliding friction
        }
    }

    const std::array<const char *, 4> names = {"FR", "FL", "RR", "RL"};
    for (const Leg leg : LEGS)
    {
        foot_geoms_[leg] = mj_name2id(model_.get(), mjOBJ_GEOM, names[leg]);
        if (foot_geoms_[leg] < 0)
        {
            throw std::runtime_error(scene + " has no foot geom " + names[leg]);
        }
    }
    imu_site_ = mj_name2id(model_.get(), mjOBJ_SITE, "imu");
    if (imu_site_ < 0)
    {
        throw std::runtime_error(scene + " has no imu site");
    }
    data_.reset(mj_makeData(model_.get()));
}

void Go2Sim::reset(const StartPose & pose)
{
    mj_resetData(model_.get(), data_.get());

    const Eigen::Quaterniond orientation =
        Eigen::AngleAxisd(pose.yaw, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX());
    data_->qpos[2] = 0.3;
    data_->qpos[3] = orientation.w();
    data_->qpos[4] = orientation.x();
    data_->qpos[5] = orientation.y();
    data_->qpos[6] = orientation.z();
    for (int motor = 0; motor < 12; ++motor)
    {
        data_->qpos[q_index_[motor]] = pose.q[motor];
    }
    mj_forward(model_.get(), data_.get());

    // Height of the floor beside the robot
    const double above[3] = {1.0, 1.0, 2.0};
    const double down[3] = {0.0, 0.0, -1.0};
    int geom = -1;
    floor_height_ = above[2] - mj_ray(model_.get(), data_.get(), above, down, nullptr, 1, -1, &geom, nullptr);

    const JointCommand hold{pose.q, Vector12::Constant(50.0), Vector12::Constant(2.0)};
    for (int i = 0; i < FALL_STEPS; ++i)
    {
        robot_model_.update(state());
        gravity_ = robot_model_.gravity();
        physics_step(hold);
    }
}

void Go2Sim::step(const JointCommand & command)
{
    robot_model_.update(state());
    gravity_ = robot_model_.gravity();

    const int steps = static_cast<int>(std::lround(CONTROL_PERIOD / PHYSICS_PERIOD));
    for (int i = 0; i < steps; ++i)
    {
        physics_step(command);
    }
}

Vector12 Go2Sim::pd_torque(
    const JointCommand & command, const Vector12 & q, const Vector12 & dq) const
{
    return command.kp.cwiseProduct(command.q_ref - q) - command.kd.cwiseProduct(dq) + gravity_;
}

void Go2Sim::physics_step(const JointCommand & command)
{
    if (!robot_timing_)
    {
        const RobotState exact = state();
        torque_ = pd_torque(command, exact.q, exact.dq);
    }
    else
    {
        if (steps_ % SENSOR_STEPS == 0)
        {
            const SensorData sensors = read_sensors();
            RobotState measured;
            measured.orientation = sensors.orientation;
            measured.q = sensors.q;
            robot_model_.update(measured);
            gravity_ = robot_model_.gravity();
            newest_torque_ = pd_torque(command, sensors.q, sensors.dq);
        }
        delayed_torques_.push_back(newest_torque_);
        torque_ = delayed_torques_.front();
        delayed_torques_.pop_front();
    }

    const Vector12 & limit = robot_model_.torque_max();
    Eigen::Map<Vector12>(data_->ctrl) = torque_.cwiseMax(-limit).cwiseMin(limit);
    mj_step(model_.get(), data_.get());

    ++steps_;
    if (on_sensors_ && steps_ % SENSOR_STEPS == 0)
    {
        on_sensors_(read_sensors());
    }
}

void Go2Sim::use_robot_timing(int delay)
{
    robot_timing_ = true;
    delayed_torques_.assign(delay, Vector12::Zero());
}

void Go2Sim::set_noise(double scale, unsigned seed)
{
    noise_ = scale;
    random_.seed(seed);
    std::normal_distribution<double> normal;
    for (int axis = 0; axis < 3; ++axis)
    {
        accelerometer_bias_[axis] = scale * ACCELEROMETER_BIAS * normal(random_);
        gyroscope_bias_[axis] = scale * GYROSCOPE_BIAS * normal(random_);
        tilt_error_[axis] = scale * TILT_NOISE * normal(random_);
    }
}

SensorData Go2Sim::read_sensors()
{
    // The "acceleration" of MuJoCo has gravity, like an accelerometer
    mj_rnePostConstraint(model_.get(), data_.get());
    double acceleration[6];  // angular, linear
    mj_objectAcceleration(model_.get(), data_.get(), mjOBJ_SITE, imu_site_, acceleration, 1);

    std::normal_distribution<double> normal;
    const auto noisy = [&](auto vector, double deviation) {
        for (double & value : vector)
        {
            value += noise_ * deviation * normal(random_);
        }
        return vector;
    };

    const RobotState exact = state();
    const Vector12 torque = Eigen::Map<const Vector12>(data_->ctrl);
    const Eigen::Vector3d gyroscope = Eigen::Map<const Eigen::Vector3d>(data_->qvel + 3);
    const Eigen::Vector3d accelerometer = Eigen::Map<const Eigen::Vector3d>(acceleration + 3);

    SensorData sensors;
    const double tilt = tilt_error_.norm();
    sensors.orientation = exact.orientation;
    if (tilt > 0.0)
    {
        sensors.orientation = Eigen::AngleAxisd(tilt, tilt_error_ / tilt) * exact.orientation;
    }
    sensors.gyroscope = noisy(gyroscope, GYROSCOPE_NOISE) + gyroscope_bias_;
    sensors.accelerometer = noisy(accelerometer, ACCELEROMETER_NOISE) + accelerometer_bias_;
    sensors.q = noisy(exact.q, POSITION_NOISE);
    sensors.dq = noisy(exact.dq, VELOCITY_NOISE);
    sensors.torque = noisy(torque, TORQUE_NOISE);
    return sensors;
}

std::array<double, 4> Go2Sim::foot_forces() const
{
    std::array<double, 4> forces{};
    for (int i = 0; i < data_->ncon; ++i)
    {
        const mjContact & contact = data_->contact[i];
        double force[6];
        mj_contactForce(model_.get(), data_.get(), i, force);
        for (const Leg leg : LEGS)
        {
            if (contact.geom[0] == foot_geoms_[leg] || contact.geom[1] == foot_geoms_[leg])
            {
                forces[leg] += std::abs(contact.frame[2]) * force[0];
            }
        }
    }
    return forces;
}

RobotState Go2Sim::state() const
{
    RobotState state;
    const double * qpos = data_->qpos;
    const double * qvel = data_->qvel;

    state.base_position = Eigen::Map<const Eigen::Vector3d>(qpos);
    state.orientation = Eigen::Quaterniond(qpos[3], qpos[4], qpos[5], qpos[6]);
    state.base_velocity = Eigen::Map<const Eigen::Vector3d>(qvel);
    // MuJoCo gives the angular velocity in the body frame
    state.angular_velocity = state.orientation * Eigen::Map<const Eigen::Vector3d>(qvel + 3);

    for (int motor = 0; motor < 12; ++motor)
    {
        state.q[motor] = qpos[q_index_[motor]];
        state.dq[motor] = qvel[v_index_[motor]];
    }
    state.torque = torque_;

    for (int i = 0; i < data_->ncon; ++i)
    {
        const mjContact & contact = data_->contact[i];
        for (const Leg leg : LEGS)
        {
            if (contact.geom[0] == foot_geoms_[leg] || contact.geom[1] == foot_geoms_[leg])
            {
                state.foot_contact[leg] = true;
            }
        }
    }
    return state;
}

bool Go2Sim::upright() const
{
    const Eigen::Vector3d up = state().orientation * Eigen::Vector3d::UnitZ();
    return up.z() > 0.94;  // less than 20 degrees
}

}  // namespace self_righting
