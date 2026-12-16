// ROS 2 node of the self-righting controller.
//
//   /lowstate  ->  estimator (every message)  ->  FSM and MPC (100 Hz)  ->  /lvlctrl_ref
//
// The estimator and the MPC run in different threads, so a slow MPC does not
// delay the estimator. Until ~/start is called, the robot holds its position.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "go2_state_estimator/state_estimator.hpp"
#include "rclcpp/rclcpp.hpp"
#include "self_righting_core/scheduler.hpp"
#include "self_righting_fsm/self_righting_fsm.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "unitree_go/msg/low_cmd.hpp"
#include "unitree_go/msg/low_state.hpp"

using namespace self_righting;
using std_srvs::srv::Trigger;
using unitree_go::msg::LowCmd;
using unitree_go::msg::LowState;

namespace
{

using Clock = std::chrono::steady_clock;

constexpr double STATE_TIMEOUT = 0.05;  // s without /lowstate
constexpr double MAX_PERIOD = 0.05;     // s between two /lowstate, longer restarts the estimator
constexpr double HOLD_TOLERANCE = 0.2;  // rad, while waiting
constexpr int WARNING_PERIOD = 1000;    // ms

const char * name(ModeId mode)
{
    switch (mode)
    {
        case ModeId::HOLD: return "HOLD";
        case ModeId::GO_SAFE: return "GO_SAFE";
        case ModeId::PREPARE_CW: return "PREPARE_CW";
        case ModeId::ROLL_CW: return "ROLL_CW";
        case ModeId::SWING_CW: return "SWING_CW";
        case ModeId::SETTLE_CW: return "SETTLE_CW";
        case ModeId::PRONE_CW: return "PRONE_CW";
        case ModeId::STAND_UP: return "STAND_UP";
        case ModeId::PREPARE_CCW: return "PREPARE_CCW";
        case ModeId::ROLL_CCW: return "ROLL_CCW";
        case ModeId::SWING_CCW: return "SWING_CCW";
        case ModeId::SETTLE_CCW: return "SETTLE_CCW";
        case ModeId::PRONE_CCW: return "PRONE_CCW";
    }
    return "unknown";
}

// Empty if some value is not valid
std::optional<SensorData> read_sensors(const LowState & msg)
{
    SensorData sensors;
    const auto & imu = msg.imu_state;
    sensors.orientation = Eigen::Quaterniond(
        imu.quaternion[0], imu.quaternion[1], imu.quaternion[2], imu.quaternion[3]);
    for (int axis = 0; axis < 3; ++axis)
    {
        sensors.gyroscope[axis] = imu.gyroscope[axis];
        sensors.accelerometer[axis] = imu.accelerometer[axis];
    }
    for (int joint = 0; joint < 12; ++joint)
    {
        sensors.q[joint] = msg.motor_state[joint].q;
        sensors.dq[joint] = msg.motor_state[joint].dq;
        sensors.torque[joint] = msg.motor_state[joint].tau_est;
    }

    const bool valid = std::abs(sensors.orientation.norm() - 1.0) < 0.1 &&
                       sensors.gyroscope.allFinite() && sensors.accelerometer.allFinite() &&
                       sensors.q.allFinite() && sensors.dq.allFinite() &&
                       sensors.torque.allFinite();
    return valid ? std::optional<SensorData>(sensors) : std::nullopt;
}

}  // namespace

class SelfRightingController : public rclcpp::Node
{
public:
    explicit SelfRightingController(const std::string & urdf_path)
    : Node("self_righting_controller"), estimator_(urdf_path), scheduler_(urdf_path)
    {
        // One group per thread
        state_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        control_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

        reference_pub_ =
            create_publisher<LowCmd>("/lvlctrl_ref", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());

        rclcpp::SubscriptionOptions state_options;
        state_options.callback_group = state_group_;
        state_sub_ = create_subscription<LowState>("/lowstate",
            rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
            [this](const LowState::SharedPtr msg) { on_state(*msg); }, state_options);

        // The services and the control step share a group: they never run together.
        start_srv_ = create_service<Trigger>("~/start",
            [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
                start(*response);
            },
            rmw_qos_profile_services_default, control_group_);
        stop_srv_ = create_service<Trigger>("~/stop",
            [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
                stop("stopped by the user");
                response->success = true;
            },
            rmw_qos_profile_services_default, control_group_);
        control_timer_ = create_wall_timer(std::chrono::duration<double>(CONTROL_PERIOD),
            [this] { control_step(); }, control_group_);

        RCLCPP_INFO(get_logger(), "Ready. Call ~/start to begin the self-righting.");
    }

private:
    // ---------------- Thread of the estimator ----------------

    void on_state(const LowState & msg)
    {
        const std::optional<SensorData> sensors = read_sensors(msg);
        if (!sensors)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), WARNING_PERIOD, "Invalid /lowstate ignored.");
            return;
        }

        // The tick is the time of the robot in ms. The simulator repeats messages.
        const uint32_t ticks = msg.tick - last_tick_;  // also correct when it overflows
        if (has_tick_ && ticks == 0)
        {
            return;
        }
        double period = 1e-3 * ticks;
        if (!has_tick_ || period > MAX_PERIOD)
        {
            if (has_tick_)
            {
                RCLCPP_WARN(get_logger(), "Gap in /lowstate: the estimator starts again.");
            }
            estimator_.reset();
            period = 0.002;
        }
        has_tick_ = true;
        last_tick_ = msg.tick;

        const RobotState & state = estimator_.update(*sensors, period);
        const std::lock_guard<std::mutex> lock(mutex_);
        state_ = state;
        state_time_ = Clock::now();
    }

    // ---------------- Thread of the control ----------------

    // Empty if there is no recent one
    std::optional<RobotState> recent_state()
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        const double age = std::chrono::duration<double>(Clock::now() - state_time_).count();
        return state_ && age < STATE_TIMEOUT ? state_ : std::nullopt;
    }

    void start(Trigger::Response & response)
    {
        if (running_)
        {
            response.message = "already running";
        }
        else if (!recent_state())
        {
            response.message = "there is no /lowstate";
        }
        else
        {
            running_ = true;
            finished_ = false;
            response.success = true;
            response.message = "started: it moves when the robot is upside down";
            RCLCPP_INFO(get_logger(), "Started.");
        }
    }

    // Holds the last joint reference
    void stop(const char * reason)
    {
        if (running_)
        {
            RCLCPP_INFO(get_logger(), "Holding the position: %s.", reason);
        }
        running_ = false;
        fsm_.reset();
        if (q_ref_)
        {
            scheduler_.reset(*q_ref_);
        }
    }

    void control_step()
    {
        const auto start = Clock::now();
        const std::optional<RobotState> state = recent_state();
        if (!state)
        {
            // Without references lvlctrl stops after its timeout.
            stop("there is no /lowstate");
            q_ref_.reset();
            return;
        }

        if (running_)
        {
            const ModeId before = fsm_.mode();
            fsm_.update(*state, scheduler_.model(), scheduler_.status());
            if (fsm_.mode() != before)
            {
                RCLCPP_INFO(get_logger(), "%s (slowest step of %s: %.1f ms)", name(fsm_.mode()),
                    name(before), 1e3 * slowest_step_);
                slowest_step_ = 0.0;
            }
            if (fsm_.finished() && !finished_)
            {
                finished_ = true;
                RCLCPP_INFO(get_logger(), "The robot stands (slowest step of %s: %.1f ms).",
                    name(fsm_.mode()), 1e3 * slowest_step_);
            }
        }
        else if (!q_ref_ || (*q_ref_ - state->q).cwiseAbs().maxCoeff() > HOLD_TOLERANCE)
        {
            // The robot was moved, for example before lvlctrl was active: do not
            // pull it back.
            q_ref_ = state->q;
            scheduler_.reset(*q_ref_);
        }

        const JointCommand command = scheduler_.step(*state, fsm_.mode());
        q_ref_ = command.q_ref;
        publish(command);

        if (scheduler_.status().solver == SolverStatus::FAILED)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), WARNING_PERIOD,
                "The MPC of %s has no solution.", name(fsm_.mode()));
        }
        const double duration = std::chrono::duration<double>(Clock::now() - start).count();
        slowest_step_ = std::max(slowest_step_, duration);
        if (duration > CONTROL_PERIOD)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), WARNING_PERIOD,
                "Slow control step in %s: %.1f ms.", name(fsm_.mode()), 1e3 * duration);
        }
    }

    void publish(const JointCommand & command)
    {
        LowCmd msg;
        for (int joint = 0; joint < 12; ++joint)
        {
            auto & motor = msg.motor_cmd[joint];
            motor.q = static_cast<float>(command.q_ref[joint]);
            motor.kp = static_cast<float>(command.kp[joint]);
            motor.kd = static_cast<float>(command.kd[joint]);
        }
        reference_pub_->publish(msg);  // lvlctrl adds the gravity torque
    }

    rclcpp::CallbackGroup::SharedPtr state_group_;
    rclcpp::CallbackGroup::SharedPtr control_group_;
    rclcpp::Publisher<LowCmd>::SharedPtr reference_pub_;
    rclcpp::Subscription<LowState>::SharedPtr state_sub_;
    rclcpp::Service<Trigger>::SharedPtr start_srv_;
    rclcpp::Service<Trigger>::SharedPtr stop_srv_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    // Only for the thread of the estimator
    StateEstimator estimator_;
    bool has_tick_{false};
    uint32_t last_tick_{0};

    // Shared by the two threads
    std::mutex mutex_;
    std::optional<RobotState> state_;
    Clock::time_point state_time_;

    // Only for the thread of the control
    Scheduler scheduler_;
    SelfRightingFsm fsm_;
    std::optional<Vector12> q_ref_;
    bool running_{false};
    bool finished_{false};
    double slowest_step_{0.0};  // s, in the current mode
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    const auto arguments = rclcpp::remove_ros_arguments(argc, argv);
    if (arguments.size() != 2)
    {
        RCLCPP_ERROR(rclcpp::get_logger("self_righting_controller"),
            "usage: self_righting_controller go2.urdf");
        return 1;
    }

    const auto node = std::make_shared<SelfRightingController>(arguments[1]);
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
