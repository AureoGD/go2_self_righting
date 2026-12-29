#pragma once

#include <limits>

#include "self_righting_core/mpc_solver.hpp"
#include "self_righting_core/robot_model.hpp"
#include "self_righting_core/types.hpp"

namespace self_righting
{

constexpr double CONTROL_PERIOD = 0.01;  // s
constexpr double JOINT_DAMPING = 0.1;    // Nm s/rad, friction of the joints

// What the modes tell the FSM. Each mode fills in only its own part.
struct ModeStatus
{
    // All modes: result of the MPC. FAILED means that q_ref did not change.
    SolverStatus solver = SolverStatus::SOLVED;
    int iterations = 0;

    // Prepare: ground force on the shoulders of the pivot legs (N)
    Eigen::Vector3d front_shoulder_force = Eigen::Vector3d::Zero();
    Eigen::Vector3d rear_shoulder_force = Eigen::Vector3d::Zero();
    // Prepare: ground force on the foot of the free rear leg, which pushes the roll (N)
    Eigen::Vector3d push_force = Eigen::Vector3d::Zero();

    // Roll: the capture point and the CoM have passed over the shoulders
    bool cp_crossed = false;
    bool com_crossed = false;

    // Swing: what the free feet still have to move (m). Infinite in other modes.
    Eigen::Vector3d front_foot_error =
        Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
    Eigen::Vector3d rear_foot_error =
        Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());

    // Settle: normal of the plane of the contacts
    Eigen::Vector3d plane_normal = Eigen::Vector3d::UnitZ();

    // Prone: the legs are in their final position
    bool prone_finished = false;
};

// Base class of the modes (Prepare, Roll, Swing, ...). A mode fills in its MPC
// problem and this class solves it.
//
// Modes have memory: create a new one every time the FSM enters the mode.
class Mode
{
public:
    virtual ~Mode() = default;

    // Change of the joint reference for this control step. It is zero if the
    // MPC could not be built or solved: see solution().status.
    // `model` must already be updated with `state`.
    Vector12 compute(const RobotModel & model, const RobotState & state, const Vector12 & q_ref);

    // Gains of the joint PD
    const Vector12 & kp() const { return kp_; }
    const Vector12 & kd() const { return kd_; }

    const ModeStatus & status() const { return status_; }
    const MpcProblem & problem() const { return problem_; }
    const MpcSolution & solution() const { return solution_; }

protected:
    // `states` counts only the states of the model, without q_ref.
    Mode(int horizon, int states, int hard, int soft);

    // Fills in problem_. Returns false if it is not possible in this state.
    virtual bool build(
        const RobotModel & model, const RobotState & state, const Vector12 & q_ref) = 0;

    // For the model dx/dt = Ac x + Bc q_ref, sets A and B of the augmented
    // state s = [x, q_ref] with input u = change of q_ref.
    void set_dynamics(const Eigen::MatrixXd & Ac, const Eigen::MatrixXd & Bc);

    const int horizon_;
    const int states_;

    Vector12 kp_ = Vector12::Constant(50.0);
    Vector12 kd_ = Vector12::Constant(3.0);

    MpcProblem problem_;
    ModeStatus status_;

private:
    MpcSolver solver_;
    MpcSolution solution_;
};

}  // namespace self_righting
