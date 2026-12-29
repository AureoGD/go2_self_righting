
#include "lowlvlctrl/lowlvlctrl_controller.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <thread>

#include <pluginlib/class_list_macros.hpp>

#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/rnea.hpp>

// ================================================================
// Unitree Go2 CRC implementation
//
// Adapted from the official Unitree ROS2 implementation:
// example/src/include/common/motor_crc.h
// example/src/src/common/motor_crc.cpp
// ================================================================

namespace
{

constexpr std::size_t GO2_MOTOR_COUNT = 20;

constexpr float POS_STOP = 2.146E+9f;
constexpr float VEL_STOP = 16000.0f;

struct BmsCmdRaw
{
    uint8_t off;
    std::array<uint8_t, 3> reserve;
};

struct MotorCmdRaw
{
    uint8_t mode;
    float q;
    float dq;
    float tau;
    float Kp;
    float Kd;
    std::array<uint32_t, 3> reserve;
};

struct LowCmdRaw
{
    std::array<uint8_t, 2> head;
    uint8_t levelFlag;
    uint8_t frameReserve;

    std::array<uint32_t, 2> SN;
    std::array<uint32_t, 2> version;

    uint16_t bandWidth;

    std::array<MotorCmdRaw, GO2_MOTOR_COUNT> motorCmd;

    BmsCmdRaw bms;

    std::array<uint8_t, 40> wirelessRemote;
    std::array<uint8_t, 12> led;
    std::array<uint8_t, 2> fan;

    uint8_t gpio;
    uint32_t reserve;

    uint32_t crc;
};

static_assert(
    sizeof(LowCmdRaw) == 812,
    "Unexpected Unitree LowCmd binary layout");

uint32_t crc32_core(const uint32_t * ptr, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFu;

    constexpr uint32_t polynomial = 0x04c11db7u;

    for (uint32_t i = 0; i < len; ++i)
    {
        uint32_t data = ptr[i];
        uint32_t bit_mask = 0x80000000u;

        for (uint32_t bit = 0; bit < 32; ++bit)
        {
            if (crc & 0x80000000u)
            {
                crc <<= 1;
                crc ^= polynomial;
            }
            else
            {
                crc <<= 1;
            }

            if (data & bit_mask)
            {
                crc ^= polynomial;
            }

            bit_mask >>= 1;
        }
    }

    return crc;
}


void get_crc(unitree_go::msg::LowCmd & msg)
{
    LowCmdRaw raw{};

    std::memcpy(raw.head.data(), msg.head.data(), 2);

    raw.levelFlag = msg.level_flag;
    raw.frameReserve = msg.frame_reserve;

    std::memcpy(raw.SN.data(), msg.sn.data(), 8);
    std::memcpy(raw.version.data(), msg.version.data(), 8);

    raw.bandWidth = msg.bandwidth;

    for (std::size_t i = 0; i < GO2_MOTOR_COUNT; ++i)
    {
        const auto & source = msg.motor_cmd[i];
        auto & destination = raw.motorCmd[i];

        destination.mode = source.mode;
        destination.q = source.q;
        destination.dq = source.dq;
        destination.tau = source.tau;
        destination.Kp = source.kp;
        destination.Kd = source.kd;

        std::memcpy(
            destination.reserve.data(),
            source.reserve.data(),
            3 * sizeof(uint32_t));
    }

    raw.bms.off = msg.bms_cmd.off;

    std::memcpy(
        raw.bms.reserve.data(),
        msg.bms_cmd.reserve.data(),
        3);

    std::memcpy(
        raw.wirelessRemote.data(),
        msg.wireless_remote.data(),
        40);

    std::memcpy(
        raw.led.data(),
        msg.led.data(),
        12);

    std::memcpy(
        raw.fan.data(),
        msg.fan.data(),
        2);

    raw.gpio = msg.gpio;
    raw.reserve = msg.reserve;

    // CRC covers the complete raw structure except its final CRC word.
    // Copy to words first: reading the struct through a uint32_t pointer
    // gives a wrong CRC when compiled with -O2.
    std::array<uint32_t, sizeof(LowCmdRaw) / sizeof(uint32_t)> words;
    std::memcpy(words.data(), &raw, sizeof(raw));

    raw.crc = crc32_core(
        words.data(), static_cast<uint32_t>(words.size() - 1));

    msg.crc = raw.crc;
}


// ================================================================
// Unitree command initialization
// ================================================================

void initialize_lowcmd(unitree_go::msg::LowCmd & cmd)
{
    cmd = unitree_go::msg::LowCmd{};

    cmd.head[0] = 0xFE;
    cmd.head[1] = 0xEF;

    cmd.level_flag = 0xFF;
    cmd.gpio = 0;

    for (std::size_t i = 0; i < GO2_MOTOR_COUNT; ++i)
    {
        auto & motor = cmd.motor_cmd[i];

        motor.mode = 0x01;

        motor.q = POS_STOP;
        motor.dq = VEL_STOP;

        motor.kp = 0.0f;
        motor.kd = 0.0f;
        motor.tau = 0.0f;
    }
}

}  // namespace


namespace lowlvlctrl
{

// ================================================================
// Initialization
// ================================================================

LowLvlCtrlController::CallbackReturn
LowLvlCtrlController::on_init()
{
    auto_declare<std::string>("urdf_path", "");
    auto_declare<double>("state_timeout", 0.1);
    auto_declare<double>("reference_timeout", 0.1);

    return CallbackReturn::SUCCESS;
}


// ================================================================
// Configure
// ================================================================

LowLvlCtrlController::CallbackReturn
LowLvlCtrlController::on_configure(
    const rclcpp_lifecycle::State &)
{
    urdf_path_ = get_node()->get_parameter("urdf_path").as_string();

    state_timeout_ =
        get_node()->get_parameter("state_timeout").as_double();

    reference_timeout_ =
        get_node()->get_parameter("reference_timeout").as_double();

    if (urdf_path_.empty() ||
        state_timeout_ <= 0.0 ||
        reference_timeout_ <= 0.0)
    {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "Invalid LowLvlCtrl configuration.");

        return CallbackReturn::ERROR;
    }


    // ------------------------------------------------------------
    // Pinocchio model
    // ------------------------------------------------------------

    try
    {
        // buildModel() appends to the model, so start from an empty one.
        model_ = pinocchio::Model();

        pinocchio::urdf::buildModel(
            urdf_path_,
            pinocchio::JointModelFreeFlyer(),
            model_);

        data_ = std::make_unique<pinocchio::Data>(model_);

        q_pin_ = pinocchio::neutral(model_);

        for (std::size_t i = 0; i < N_JOINTS; ++i)
        {
            const double limit =
                model_.effortLimit[ROBOT_TO_PIN_V[i]];

            if (!std::isfinite(limit) || limit <= 0.0)
            {
                RCLCPP_ERROR(
                    get_node()->get_logger(),
                    "Invalid effort limit for motor %zu.",
                    i);

                return CallbackReturn::ERROR;
            }

            torque_limits_[i] = limit;
        }
    }
    catch (const std::exception & e)
    {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "Pinocchio initialization failed: %s",
            e.what());

        return CallbackReturn::ERROR;
    }


    // ------------------------------------------------------------
    // Initialize real-time buffers
    // ------------------------------------------------------------

    RobotState initial_state;
    state_buffer_.writeFromNonRT(initial_state);

    Reference initial_reference;
    reference_buffer_.writeFromNonRT(initial_reference);


    // ------------------------------------------------------------
    // Subscribers
    // ------------------------------------------------------------

    lowstate_sub_ =
        get_node()->create_subscription<unitree_go::msg::LowState>(
            "/lowstate",
            rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
            std::bind(
                &LowLvlCtrlController::lowstate_callback,
                this,
                std::placeholders::_1));

    reference_sub_ =
        get_node()->create_subscription<unitree_go::msg::LowCmd>(
            "/lowlvlctrl_ref",
            rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
            std::bind(
                &LowLvlCtrlController::reference_callback,
                this,
                std::placeholders::_1));


    // ------------------------------------------------------------
    // LowCmd publisher
    // ------------------------------------------------------------

    // Match the simulator's BEST_EFFORT subscriber QoS.

    lowcmd_pub_ =
        get_node()->create_publisher<unitree_go::msg::LowCmd>(
            "/lowcmd",
            rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());

    realtime_lowcmd_pub_ =
        std::make_unique<
            realtime_tools::RealtimePublisher<unitree_go::msg::LowCmd>>(
                lowcmd_pub_);


    RCLCPP_INFO(
        get_node()->get_logger(),
        "LowLvlCtrl configured: 12 joints, Pinocchio nq=%d nv=%d.",
        static_cast<int>(model_.nq),
        static_cast<int>(model_.nv));

    return CallbackReturn::SUCCESS;
}


// ================================================================
// Activate / deactivate
// ================================================================

LowLvlCtrlController::CallbackReturn
LowLvlCtrlController::on_activate(
    const rclcpp_lifecycle::State &)
{
    RCLCPP_INFO(
        get_node()->get_logger(),
        "LowLvlCtrl activated.");

    return CallbackReturn::SUCCESS;
}


LowLvlCtrlController::CallbackReturn
LowLvlCtrlController::on_deactivate(
    const rclcpp_lifecycle::State &)
{
    // The simulator keeps applying the last command it received, so
    // finish with zero torque. Retry briefly if the publisher is busy.
    bool sent = false;

    for (int attempt = 0; attempt < 10 && !sent; ++attempt)
    {
        sent = publish_torque({});

        if (!sent)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    if (!sent)
    {
        RCLCPP_WARN(
            get_node()->get_logger(),
            "Could not send the final zero-torque command.");
    }

    RCLCPP_INFO(
        get_node()->get_logger(),
        "LowLvlCtrl deactivated.");

    return CallbackReturn::SUCCESS;
}


// ================================================================
// Cleanup
// ================================================================

LowLvlCtrlController::CallbackReturn
LowLvlCtrlController::on_cleanup(
    const rclcpp_lifecycle::State &)
{
    lowstate_sub_.reset();
    reference_sub_.reset();

    realtime_lowcmd_pub_.reset();
    lowcmd_pub_.reset();

    data_.reset();

    return CallbackReturn::SUCCESS;
}


// ================================================================
// ros2_control interfaces
// ================================================================

controller_interface::InterfaceConfiguration
LowLvlCtrlController::command_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config;

    config.type =
        controller_interface::interface_configuration_type::NONE;

    return config;
}


controller_interface::InterfaceConfiguration
LowLvlCtrlController::state_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config;

    config.type =
        controller_interface::interface_configuration_type::NONE;

    return config;
}


// ================================================================
// LowState callback
// ================================================================

void LowLvlCtrlController::lowstate_callback(
    const unitree_go::msg::LowState::SharedPtr msg)
{
    RobotState state;

    for (std::size_t i = 0; i < N_JOINTS; ++i)
    {
        state.q[i] = msg->motor_state[i].q;
        state.dq[i] = msg->motor_state[i].dq;

        if (!std::isfinite(state.q[i]) ||
            !std::isfinite(state.dq[i]))
        {
            return;
        }
    }

    // Unitree: w, x, y, z.
    // Pinocchio: x, y, z, w.

    state.quaternion = {
        msg->imu_state.quaternion[1],
        msg->imu_state.quaternion[2],
        msg->imu_state.quaternion[3],
        msg->imu_state.quaternion[0]
    };

    double norm = 0.0;

    for (const double value : state.quaternion)
    {
        norm += value * value;
    }

    norm = std::sqrt(norm);

    if (!std::isfinite(norm) || norm < 1e-6)
    {
        return;
    }

    for (double & value : state.quaternion)
    {
        value /= norm;
    }

    state.received_at = std::chrono::steady_clock::now();
    state.valid = true;

    state_buffer_.writeFromNonRT(state);
}


// ================================================================
// Reference callback
// ================================================================

void LowLvlCtrlController::reference_callback(
    const unitree_go::msg::LowCmd::SharedPtr msg)
{
    Reference reference;

    for (std::size_t i = 0; i < N_JOINTS; ++i)
    {
        const auto & motor = msg->motor_cmd[i];

        reference.q[i] = motor.q;
        reference.dq[i] = motor.dq;
        reference.tau[i] = motor.tau;
        reference.kp[i] = motor.kp;
        reference.kd[i] = motor.kd;

        if (!std::isfinite(reference.q[i]) ||
            !std::isfinite(reference.dq[i]) ||
            !std::isfinite(reference.tau[i]) ||
            !std::isfinite(reference.kp[i]) ||
            !std::isfinite(reference.kd[i]) ||
            reference.kp[i] < 0.0 ||
            reference.kd[i] < 0.0)
        {
            RCLCPP_WARN(
                get_node()->get_logger(),
                "Rejected invalid reference at motor %zu.",
                i);

            return;
        }
    }

    reference.received_at = std::chrono::steady_clock::now();
    reference.valid = true;

    reference_buffer_.writeFromNonRT(reference);
}


// ================================================================
// Publish torque command
// ================================================================

bool LowLvlCtrlController::publish_torque(
    const std::array<double, N_JOINTS> & torque)
{
    if (!realtime_lowcmd_pub_ ||
        !realtime_lowcmd_pub_->trylock())
    {
        return false;
    }

    auto & cmd = realtime_lowcmd_pub_->msg_;

    initialize_lowcmd(cmd);

    // Pure torque control for the 12 Go2 joints.
    for (std::size_t i = 0; i < N_JOINTS; ++i)
    {
        cmd.motor_cmd[i].tau = static_cast<float>(torque[i]);
    }

    // Generate CRC after all command fields have been populated.
    get_crc(cmd);

    realtime_lowcmd_pub_->unlockAndPublish();

    return true;
}


// ================================================================
// Main control update
// ================================================================

controller_interface::return_type LowLvlCtrlController::update(
    const rclcpp::Time &,
    const rclcpp::Duration &)
{
    const auto * state = state_buffer_.readFromRT();
    const auto * reference = reference_buffer_.readFromRT();

    std::array<double, N_JOINTS> torque{};

    const auto now = std::chrono::steady_clock::now();

    // ------------------------------------------------------------
    // State and reference freshness
    // ------------------------------------------------------------

    const bool state_valid =
        state != nullptr &&
        state->valid &&
        std::chrono::duration<double>(
            now - state->received_at).count() <= state_timeout_;

    const bool reference_valid =
        reference != nullptr &&
        reference->valid &&
        std::chrono::duration<double>(
            now - reference->received_at).count() <= reference_timeout_;

    if (!state_valid || !reference_valid)
    {
        // Simulation fallback: active torque mode with zero torque.
        // This is NOT a validated physical-robot safety strategy.
        publish_torque(torque);

        return controller_interface::return_type::OK;
    }


    // ------------------------------------------------------------
    // Update Pinocchio configuration
    // ------------------------------------------------------------

    // Base translation is set to zero. Gravity compensation for the
    // actuated joints uses the measured base orientation.

    q_pin_[0] = 0.0;
    q_pin_[1] = 0.0;
    q_pin_[2] = 0.0;

    q_pin_[3] = state->quaternion[0];
    q_pin_[4] = state->quaternion[1];
    q_pin_[5] = state->quaternion[2];
    q_pin_[6] = state->quaternion[3];

    for (std::size_t i = 0; i < N_JOINTS; ++i)
    {
        q_pin_[ROBOT_TO_PIN_Q[i]] = state->q[i];
    }


    // ------------------------------------------------------------
    // Gravity compensation
    // ------------------------------------------------------------

    pinocchio::computeGeneralizedGravity(
        model_,
        *data_,
        q_pin_);

    const Eigen::VectorXd & gravity = data_->g;


    // ------------------------------------------------------------
    // Joint torque computation
    // ------------------------------------------------------------

    for (std::size_t i = 0; i < N_JOINTS; ++i)
    {
        const double position_error =
            reference->q[i] - state->q[i];

        const double velocity_error =
            reference->dq[i] - state->dq[i];

        const double gravity_torque =
            gravity[ROBOT_TO_PIN_V[i]];

        torque[i] =
            reference->kp[i] * position_error +
            reference->kd[i] * velocity_error +
            reference->tau[i] +
            gravity_torque;

        // URDF effort saturation.

        torque[i] = std::clamp(
            torque[i],
            -torque_limits_[i],
             torque_limits_[i]);
    }


    // ------------------------------------------------------------
    // Publish
    // ------------------------------------------------------------

    publish_torque(torque);

    return controller_interface::return_type::OK;
}

}  // namespace lowlvlctrl


PLUGINLIB_EXPORT_CLASS(
    lowlvlctrl::LowLvlCtrlController,
    controller_interface::ControllerInterface
)
