
#ifndef LOWLVLCTRL__LOWLVLCTRL_CONTROLLER_HPP_
#define LOWLVLCTRL__LOWLVLCTRL_CONTROLLER_HPP_

#include <array>
#include <chrono>
#include <memory>
#include <string>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"

#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"

#include "unitree_go/msg/low_state.hpp"
#include "unitree_go/msg/low_cmd.hpp"

#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>

#include <Eigen/Core>

namespace lowlvlctrl
{

class LowLvlCtrlController : public controller_interface::ControllerInterface
{
public:
    using CallbackReturn = controller_interface::CallbackReturn;

    CallbackReturn on_init() override;

    CallbackReturn on_configure(
        const rclcpp_lifecycle::State & previous_state) override;

    CallbackReturn on_activate(
        const rclcpp_lifecycle::State & previous_state) override;

    CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State & previous_state) override;

    CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::InterfaceConfiguration
    command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration
    state_interface_configuration() const override;

    controller_interface::return_type update(
        const rclcpp::Time & time,
        const rclcpp::Duration & period) override;

private:
    static constexpr std::size_t N_JOINTS = 12;

    struct RobotState
    {
        std::array<double, N_JOINTS> q{};
        std::array<double, N_JOINTS> dq{};

        // Quaternion in Pinocchio order: x, y, z, w.
        std::array<double, 4> quaternion{0.0, 0.0, 0.0, 1.0};

        std::chrono::steady_clock::time_point received_at{};
        bool valid{false};
    };

    struct Reference
    {
        std::array<double, N_JOINTS> q{};
        std::array<double, N_JOINTS> dq{};
        std::array<double, N_JOINTS> tau{};
        std::array<double, N_JOINTS> kp{};
        std::array<double, N_JOINTS> kd{};

        std::chrono::steady_clock::time_point received_at{};
        bool valid{false};
    };

    void lowstate_callback(
        const unitree_go::msg::LowState::SharedPtr msg);

    void reference_callback(
        const unitree_go::msg::LowCmd::SharedPtr msg);

    // Returns false if the publisher was busy and nothing was sent.
    bool publish_torque(
        const std::array<double, N_JOINTS> & torque);

    std::string urdf_path_;

    double state_timeout_{0.1};
    double reference_timeout_{0.1};

    rclcpp::Subscription<unitree_go::msg::LowState>::SharedPtr
        lowstate_sub_;

    rclcpp::Subscription<unitree_go::msg::LowCmd>::SharedPtr
        reference_sub_;

    rclcpp::Publisher<unitree_go::msg::LowCmd>::SharedPtr
        lowcmd_pub_;

    std::unique_ptr<
        realtime_tools::RealtimePublisher<unitree_go::msg::LowCmd>>
        realtime_lowcmd_pub_;

    realtime_tools::RealtimeBuffer<RobotState> state_buffer_;
    realtime_tools::RealtimeBuffer<Reference> reference_buffer_;

    pinocchio::Model model_;
    std::unique_ptr<pinocchio::Data> data_;

    Eigen::VectorXd q_pin_;

    std::array<double, N_JOINTS> torque_limits_{};

    static constexpr std::array<int, N_JOINTS> ROBOT_TO_PIN_Q = {
        10, 11, 12,
         7,  8,  9,
        16, 17, 18,
        13, 14, 15
    };

    static constexpr std::array<int, N_JOINTS> ROBOT_TO_PIN_V = {
         9, 10, 11,
         6,  7,  8,
        15, 16, 17,
        12, 13, 14
    };
};

}  // namespace lowlvlctrl

#endif  // LOWLVLCTRL__LOWLVLCTRL_CONTROLLER_HPP_
