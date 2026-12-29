#pragma once

#include <array>
#include <deque>
#include <functional>
#include <memory>
#include <random>
#include <string>

#include <mujoco/mujoco.h>

#include "go2_state_estimator/state_estimator.hpp"
#include "self_righting_core/scheduler.hpp"

namespace self_righting
{

// Initial condition: upside down, 0.3 m above the floor
struct StartPose
{
    double yaw;
    Vector12 q;
};

constexpr double SENSOR_PERIOD = 0.002;  // s, of /lowstate

// The Go2 in MuJoCo with the joint PD of lowlvlctrl. It starts with the same timing
// as the Python simulator: physics and PD at 1 kHz, gravity torque at 100 Hz.
class Go2Sim
{
public:
    // A negative friction keeps the values of the scene
    Go2Sim(const std::string & scene, const std::string & urdf, double friction);

    // Called with every new measurement, every SENSOR_PERIOD
    void on_sensors(std::function<void(const SensorData &)> function) { on_sensors_ = function; }

    // Noise of the sensors. 0: none, 1: what we expect from the robot
    void set_noise(double scale, unsigned seed);

    // Timing of the real robot: PD and gravity torque at 500 Hz, from the sensors
    // (with their noise), applied `delay` ms later.
    void use_robot_timing(int delay);

    // Puts the robot in the pose and lets it fall for 0.1 s
    void reset(const StartPose & pose);

    // Simulates one CONTROL_PERIOD
    void step(const JointCommand & command);

    // Exact state, read from MuJoCo. The torque is the last one of the PD,
    // before its limit, as in Python.
    RobotState state() const;

    // Vertical force of the floor on each foot (N), in Leg order
    std::array<double, 4> foot_forces() const;

    // m. It is 0.025 in the scene of the Python simulator.
    double floor_height() const { return floor_height_; }

    bool upright() const;
    double time() const { return data_->time; }

private:
    void physics_step(const JointCommand & command);
    SensorData read_sensors();
    Vector12 pd_torque(const JointCommand & command, const Vector12 & q, const Vector12 & dq) const;

    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
    std::array<int, 12> q_index_{};  // of each motor in MuJoCo's qpos
    std::array<int, 12> v_index_{};  // and in its qvel
    std::array<int, 4> foot_geoms_{};
    int imu_site_{-1};
    double floor_height_{0.0};
    int steps_{0};  // of physics
    std::function<void(const SensorData &)> on_sensors_;

    bool robot_timing_{false};
    Vector12 newest_torque_ = Vector12::Zero();
    std::deque<Vector12> delayed_torques_;  // one per physics step

    std::mt19937 random_;
    double noise_{0.0};
    Eigen::Vector3d accelerometer_bias_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d tilt_error_ = Eigen::Vector3d::Zero();  // rotation, world frame
    Eigen::Vector3d gyroscope_bias_ = Eigen::Vector3d::Zero();

    RobotModel robot_model_;  // for the gravity torque
    Vector12 gravity_ = Vector12::Zero();
    Vector12 torque_ = Vector12::Zero();
};

}  // namespace self_righting
