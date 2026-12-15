#include "go2_sim.hpp"

#include <cmath>
#include <stdexcept>

namespace self_righting
{

namespace
{

constexpr double PHYSICS_PERIOD = 0.001;  // s
constexpr int FALL_STEPS = 100;           // of physics

// Position of the parts of MuJoCo's qpos and qvel
constexpr int QPOS_JOINTS = 7;
constexpr int QVEL_JOINTS = 6;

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
    if (model_->nq != QPOS_JOINTS + 12 || model_->nu != 12)
    {
        throw std::runtime_error(scene + " must have only the Go2, with 12 motors");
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
    Eigen::Map<Vector12>(data_->qpos + QPOS_JOINTS) = pose.q;
    mj_forward(model_.get(), data_.get());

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

void Go2Sim::physics_step(const JointCommand & command)
{
    const Eigen::Map<const Vector12> q(data_->qpos + QPOS_JOINTS);
    const Eigen::Map<const Vector12> dq(data_->qvel + QVEL_JOINTS);

    torque_ = command.kp.cwiseProduct(command.q_ref - q) - command.kd.cwiseProduct(dq) + gravity_;
    const Vector12 & limit = robot_model_.torque_max();
    Eigen::Map<Vector12>(data_->ctrl) = torque_.cwiseMax(-limit).cwiseMin(limit);
    mj_step(model_.get(), data_.get());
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

    state.q = Eigen::Map<const Vector12>(qpos + QPOS_JOINTS);
    state.dq = Eigen::Map<const Vector12>(qvel + QVEL_JOINTS);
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
