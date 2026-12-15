#pragma once

#include "self_righting_core/types.hpp"

namespace self_righting
{

// Pushes the capture point (CP) over the line between the two shoulders that
// the robot rolls on, and remembers whether the CP and the CoM have crossed it.
//
// The constraint is
//     normal . (com + com_velocity / omega_0) >= lower_bound
//
// It has memory: create a new one every time a mode starts.
class CapturePoint
{
public:
    explicit CapturePoint(Side side) : side_(side) {}

    // Call once per control step. Returns false if the line between the
    // shoulders is almost vertical, which leaves no side to cross to.
    [[nodiscard]] bool update(
        const Eigen::Vector3d & front_shoulder, const Eigen::Vector3d & rear_shoulder,
        const Eigen::Vector3d & com, const Eigen::Vector3d & com_velocity);

    const Eigen::Vector3d & normal() const { return normal_; }
    double omega_0() const { return omega_0_; }
    double lower_bound() const { return lower_bound_; }

    bool cp_crossed() const { return cp_crossed_; }
    bool com_crossed() const { return com_crossed_; }

private:
    Side side_;
    Eigen::Vector3d normal_ = Eigen::Vector3d::Zero();
    double omega_0_{0.0};
    double lower_bound_{0.0};

    bool started_{false};
    bool cp_crossed_{false};
    bool com_crossed_{false};
};

}  // namespace self_righting
