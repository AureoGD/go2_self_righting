#pragma once

#include "self_righting_core/types.hpp"

namespace self_righting
{

// Path of one foot: a Bezier curve with 5 control points. The foot's own
// progress decides how far along the path the reference is.
class SwingPath
{
public:
    // lift and descent place the control points next to the middle one
    SwingPath(double lift, double descent) : lift_(lift), descent_(descent) {}

    void start(
        const Eigen::Vector3d & foot, const Eigen::Vector3d & middle, const Eigen::Vector3d & end);
    void move_end(const Eigen::Vector3d & end);
    const Eigen::Vector3d & end() const { return points_[4]; }

    // Foot positions over the MPC horizon, one per row
    Eigen::MatrixX3d sample(const Eigen::Vector3d & foot, int horizon, double dt);

private:
    double lift_;
    double descent_;
    std::array<Eigen::Vector3d, 5> points_{};
    double progress_{0.0};  // 0 at the start of the path, 1 at the end
};

// Takes the two free feet over the robot to the other side of the shoulders.
//
// It has memory: create a new one every time the Swing mode starts.
class SwingPlanner
{
public:
    SwingPlanner(int horizon, double dt) : horizon_(horizon), dt_(dt) {}

    // Call once per control step. The paths start at the feet given in the
    // first call; later calls only move their end.
    // contacts: front foot, front shoulder, rear shoulder, rear foot of the
    // side on the ground.
    void update(
        const Points & contacts, const Eigen::Vector3d & front_foot,
        const Eigen::Vector3d & rear_foot);

    // Foot positions over the MPC horizon, one per row
    const Eigen::MatrixX3d & front_reference() const { return front_reference_; }
    const Eigen::MatrixX3d & rear_reference() const { return rear_reference_; }

    // What is missing to the end of the path
    const Eigen::Vector3d & front_error() const { return front_error_; }
    const Eigen::Vector3d & rear_error() const { return rear_error_; }
    // Where the free feet land
    const Eigen::Vector3d & front_end() const { return front_.end(); }
    const Eigen::Vector3d & rear_end() const { return rear_.end(); }

private:
    int horizon_;
    double dt_;
    bool started_{false};

    SwingPath front_{0.2, 0.5};
    SwingPath rear_{0.6, 0.6};

    Eigen::MatrixX3d front_reference_;
    Eigen::MatrixX3d rear_reference_;
    Eigen::Vector3d front_error_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d rear_error_ = Eigen::Vector3d::Zero();
};

}  // namespace self_righting
