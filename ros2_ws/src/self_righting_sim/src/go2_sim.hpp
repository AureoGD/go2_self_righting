#pragma once

#include <array>
#include <memory>
#include <string>

#include <mujoco/mujoco.h>

#include "self_righting_core/scheduler.hpp"

namespace self_righting
{

// Initial condition: upside down, 0.3 m above the floor
struct StartPose
{
    double yaw;
    Vector12 q;
};

// The Go2 in MuJoCo with the joint PD of lvlctrl, with the same timing as the
// Python simulator: physics and PD at 1 kHz, gravity torque at 100 Hz.
class Go2Sim
{
public:
    // A negative friction keeps the values of the scene
    Go2Sim(const std::string & scene, const std::string & urdf, double friction);

    // Puts the robot in the pose and lets it fall for 0.1 s
    void reset(const StartPose & pose);

    // Simulates one CONTROL_PERIOD
    void step(const JointCommand & command);

    // Exact state, read from MuJoCo. The torque is the last one of the PD,
    // before its limit, as in Python.
    RobotState state() const;

    bool upright() const;
    double time() const { return data_->time; }

private:
    void physics_step(const JointCommand & command);

    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
    std::array<int, 4> foot_geoms_{};

    RobotModel robot_model_;  // for the gravity torque
    Vector12 gravity_ = Vector12::Zero();
    Vector12 torque_ = Vector12::Zero();
};

}  // namespace self_righting
