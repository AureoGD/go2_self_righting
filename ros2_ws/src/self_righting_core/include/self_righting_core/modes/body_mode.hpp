#pragma once

#include "self_righting_core/constraints.hpp"
#include "self_righting_core/gamma_builder.hpp"
#include "self_righting_core/mode.hpp"

namespace self_righting
{

// Common part of Roll, Swing, Settle and StandUp: the MPC predicts the motion
// of the body on its contacts. The contacts do not slide, and the joint PD
// gives the contact forces.
class BodyMode : public Mode
{
protected:
    // First row of each part of the state. A mode can add states after BODY_STATES.
    enum State
    {
        COM_VELOCITY = 0,
        ANGULAR_VELOCITY = 3,
        JOINTS = 6,
        COM = 18,
        ORIENTATION = 21,
        GRAVITY = 25,
        BODY_STATES = 26
    };

    BodyMode(int horizon, int states, int hard, int soft, const LegRoles & roles);

    // Updates gamma_, Ac_, Bc_ and s0. Then the mode calls set_dynamics(Ac_, Bc_).
    // Returns false if a contact is degenerate.
    [[nodiscard]] bool update_body(
        const RobotModel & model, const RobotState & state, const Vector12 & q_ref);

    // Matrix T of the joint torque = T * s, with s the augmented state
    Eigen::MatrixXd torque_matrix() const;

    // Keeps the CoM and the capture point, com + com_velocity / omega_0, inside
    // the region. Uses two hard constraints per half plane, from `row` on.
    void limit_com_and_cp(int row, const HalfPlanes & region, double omega_0);

    // Frequency of the pendulum with the CoM above the mean height of the contacts
    static double pendulum_frequency(const Points & contacts, const Eigen::Vector3d & com);

    const LegRoles roles_;

    // Speed of the joints that follow their reference without moving the body:
    // dq/dt = speed * (q_ref - q). Zero for all the others.
    Vector12 free_joint_speed_ = Vector12::Zero();

    Gamma gamma_;
    Eigen::MatrixXd Ac_;
    Eigen::MatrixXd Bc_;
};

}  // namespace self_righting
