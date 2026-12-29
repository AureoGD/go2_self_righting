// ros2_control controller of the self-righting.
//
//   /lowstate  ->  estimator (500 Hz)  ->  FSM and MPC (100 Hz)  ->  /lowlvlctrl_ref
//
// The MPC is too slow for update(), which shares its 500 Hz loop with lowlvlctrl.
// So update() only runs the estimator and wakes up a worker thread, which runs
// the FSM and the MPC. Until ~/start is called, the robot holds its position.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "controller_interface/controller_interface.hpp"
#include "go2_state_estimator/state_estimator.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "self_righting_core/scheduler.hpp"
#include "self_righting_fsm/self_righting_fsm.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "unitree_go/msg/low_cmd.hpp"
#include "unitree_go/msg/low_state.hpp"

using std_srvs::srv::Trigger;
using unitree_go::msg::LowCmd;
using unitree_go::msg::LowState;

namespace self_righting
{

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

class SelfRightingController : public controller_interface::ControllerInterface
{
public:
    using CallbackReturn = controller_interface::CallbackReturn;
    using InterfaceConfiguration = controller_interface::InterfaceConfiguration;

    ~SelfRightingController() override { stop_worker(); }

    CallbackReturn on_init() override
    {
        auto_declare<std::string>("urdf_path", "");
        return CallbackReturn::SUCCESS;
    }

    // The robot is read and commanded with topics, as in lowlvlctrl.
    InterfaceConfiguration command_interface_configuration() const override
    {
        return {controller_interface::interface_configuration_type::NONE, {}};
    }

    InterfaceConfiguration state_interface_configuration() const override
    {
        return {controller_interface::interface_configuration_type::NONE, {}};
    }

    CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
    {
        const std::string urdf_path = get_node()->get_parameter("urdf_path").as_string();
        try
        {
            estimator_ = std::make_unique<StateEstimator>(urdf_path);
            scheduler_ = std::make_unique<Scheduler>(urdf_path);
        }
        catch (const std::exception & error)
        {
            RCLCPP_ERROR(logger(), "Could not load urdf_path '%s': %s",
                urdf_path.c_str(), error.what());
            return CallbackReturn::ERROR;
        }

        const auto node = get_node();
        samples_.writeFromNonRT(Sample());
        reference_pub_ = node->create_publisher<LowCmd>(
            "/lowlvlctrl_ref", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
        state_sub_ = node->create_subscription<LowState>("/lowstate",
            rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
            [this](const LowState::SharedPtr msg) { on_state(*msg); });
        start_srv_ = node->create_service<Trigger>("~/start",
            [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
                start(*response);
            });
        stop_srv_ = node->create_service<Trigger>("~/stop",
            [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
                const std::lock_guard<std::mutex> lock(control_mutex_);
                stop("stopped by the user");
                response->success = true;
            });

        // Created here and not in on_activate(), which runs in the real-time
        // thread: the worker would get its priority.
        worker_exit_ = false;
        worker_ = std::thread([this] { work(); });
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
    {
        has_tick_ = false;
        since_step_ = 0.0;
        restart_ = true;
        active_ = true;
        RCLCPP_INFO(logger(), "Ready. Call ~/start to begin the self-righting.");
        return CallbackReturn::SUCCESS;
    }

    // Without references lowlvlctrl stops after its timeout.
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
    {
        active_ = false;
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
    {
        state_sub_.reset();
        start_srv_.reset();
        stop_srv_.reset();
        stop_worker();
        reference_pub_.reset();
        return CallbackReturn::SUCCESS;
    }

    // ---------------- Real-time thread (500 Hz) ----------------

    controller_interface::return_type update(
        const rclcpp::Time &, const rclcpp::Duration & period) override
    {
        const Sample & sample = *samples_.readFromRT();
        if (sample.valid)
        {
            estimate(sample);
        }

        // Wake up the worker every CONTROL_PERIOD, rounded to the closest cycle
        since_step_ = std::min(since_step_ + period.seconds(), CONTROL_PERIOD);
        const bool step = since_step_ + 0.5 * period.seconds() >= CONTROL_PERIOD;

        // Never wait here: if the worker is copying the state, try in the next cycle
        std::unique_lock<std::mutex> lock(state_mutex_, std::try_to_lock);
        if (lock && has_tick_)
        {
            state_ = estimator_->state();
            state_time_ = sample.time;
        }
        if (lock && step)
        {
            since_step_ -= CONTROL_PERIOD;
            step_requested_ = true;
            lock.unlock();
            wake_up_.notify_one();
        }
        return controller_interface::return_type::OK;
    }

private:
    struct Sample
    {
        SensorData sensors;
        uint32_t tick{0};  // ms, time of the robot
        Clock::time_point time;
        bool valid{false};
    };

    rclcpp::Logger logger() const { return get_node()->get_logger(); }

    void estimate(const Sample & sample)
    {
        // The same message can be read twice, and the simulator repeats messages.
        const uint32_t ticks = sample.tick - last_tick_;  // also correct when it overflows
        if (has_tick_ && ticks == 0)
        {
            return;
        }
        double period = 1e-3 * ticks;
        if (!has_tick_ || period > MAX_PERIOD)
        {
            if (has_tick_)
            {
                RCLCPP_WARN(logger(), "Gap in /lowstate: the estimator starts again.");
            }
            estimator_->reset();
            period = 0.002;
        }
        has_tick_ = true;
        last_tick_ = sample.tick;
        estimator_->update(sample.sensors, period);
    }

    // ---------------- Thread of the topics and services ----------------

    void on_state(const LowState & msg)
    {
        const std::optional<SensorData> sensors = read_sensors(msg);
        if (!sensors)
        {
            RCLCPP_WARN_THROTTLE(logger(), *get_node()->get_clock(), WARNING_PERIOD,
                "Invalid /lowstate ignored.");
            return;
        }
        samples_.writeFromNonRT(Sample{*sensors, msg.tick, Clock::now(), true});
    }

    void start(Trigger::Response & response)
    {
        const std::lock_guard<std::mutex> lock(control_mutex_);
        if (!active_ || restart_)
        {
            response.message = "the controller is not active";
        }
        else if (running_)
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
            RCLCPP_INFO(logger(), "Started.");
        }
    }

    // ---------------- Worker thread (100 Hz) ----------------

    void work()
    {
        while (true)
        {
            {
                std::unique_lock<std::mutex> lock(state_mutex_);
                wake_up_.wait(lock, [this] { return step_requested_ || worker_exit_; });
                step_requested_ = false;
                if (worker_exit_)
                {
                    return;
                }
            }

            const std::lock_guard<std::mutex> lock(control_mutex_);
            try
            {
                if (active_)
                {
                    control_step();
                }
            }
            catch (const std::exception & error)
            {
                // An exception here would also end lowlvlctrl, which is in this process.
                RCLCPP_ERROR(logger(),
                    "No more references, activate the controller again: %s", error.what());
                active_ = false;
            }
        }
    }

    void stop_worker()
    {
        if (worker_.joinable())
        {
            {
                const std::lock_guard<std::mutex> lock(state_mutex_);
                worker_exit_ = true;
            }
            wake_up_.notify_one();
            worker_.join();
        }
    }

    // Empty if there is no recent one
    std::optional<RobotState> recent_state()
    {
        const std::lock_guard<std::mutex> lock(state_mutex_);
        const double age = std::chrono::duration<double>(Clock::now() - state_time_).count();
        return state_ && age < STATE_TIMEOUT ? state_ : std::nullopt;
    }

    // Holds the last joint reference
    void stop(const char * reason)
    {
        if (running_)
        {
            RCLCPP_INFO(logger(), "Holding the position: %s.", reason);
        }
        running_ = false;
        fsm_.reset();
        if (q_ref_)
        {
            scheduler_->reset(*q_ref_);
        }
    }

    void control_step()
    {
        const auto start = Clock::now();
        if (restart_)
        {
            stop("the controller was activated again");
            q_ref_.reset();
            restart_ = false;
        }

        const std::optional<RobotState> state = recent_state();
        if (!state)
        {
            // Without references lowlvlctrl stops after its timeout.
            stop("there is no /lowstate");
            q_ref_.reset();
            return;
        }

        if (running_)
        {
            const ModeId before = fsm_.mode();
            fsm_.update(*state, scheduler_->model(), scheduler_->status());
            if (fsm_.mode() != before)
            {
                RCLCPP_INFO(logger(), "%s (slowest step of %s: %.1f ms)", name(fsm_.mode()),
                    name(before), 1e3 * slowest_step_);
                slowest_step_ = 0.0;
            }
            if (fsm_.finished() && !finished_)
            {
                finished_ = true;
                RCLCPP_INFO(logger(), "The robot stands (slowest step of %s: %.1f ms).",
                    name(fsm_.mode()), 1e3 * slowest_step_);
            }
        }
        else if (!q_ref_ || (*q_ref_ - state->q).cwiseAbs().maxCoeff() > HOLD_TOLERANCE)
        {
            // The robot was moved, for example before lowlvlctrl was active: do not
            // pull it back.
            q_ref_ = state->q;
            scheduler_->reset(*q_ref_);
        }

        const JointCommand command = scheduler_->step(*state, fsm_.mode());
        q_ref_ = command.q_ref;
        publish(command);

        if (scheduler_->status().solver == SolverStatus::FAILED)
        {
            RCLCPP_WARN_THROTTLE(logger(), *get_node()->get_clock(), WARNING_PERIOD,
                "The MPC of %s has no solution.", name(fsm_.mode()));
        }
        const double duration = std::chrono::duration<double>(Clock::now() - start).count();
        slowest_step_ = std::max(slowest_step_, duration);
        if (duration > CONTROL_PERIOD)
        {
            RCLCPP_WARN_THROTTLE(logger(), *get_node()->get_clock(), WARNING_PERIOD,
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
        reference_pub_->publish(msg);  // lowlvlctrl adds the gravity torque
    }

    rclcpp::Publisher<LowCmd>::SharedPtr reference_pub_;
    rclcpp::Subscription<LowState>::SharedPtr state_sub_;
    rclcpp::Service<Trigger>::SharedPtr start_srv_;
    rclcpp::Service<Trigger>::SharedPtr stop_srv_;

    std::thread worker_;
    std::atomic<bool> active_{false};
    std::atomic<bool> restart_{false};  // activated, the worker did not see it yet

    // From /lowstate to update()
    realtime_tools::RealtimeBuffer<Sample> samples_;

    // Only for update()
    std::unique_ptr<StateEstimator> estimator_;
    bool has_tick_{false};
    uint32_t last_tick_{0};
    double since_step_{0.0};  // s

    // From update() to the worker. Locked only for short copies.
    std::mutex state_mutex_;
    std::condition_variable wake_up_;
    std::optional<RobotState> state_;
    Clock::time_point state_time_;
    bool step_requested_{false};
    bool worker_exit_{false};

    // For the worker and the services. Locked during the whole control step.
    std::mutex control_mutex_;
    std::unique_ptr<Scheduler> scheduler_;
    SelfRightingFsm fsm_;
    std::optional<Vector12> q_ref_;
    bool running_{false};
    bool finished_{false};
    double slowest_step_{0.0};  // s, in the current mode
};

}  // namespace self_righting

PLUGINLIB_EXPORT_CLASS(
    self_righting::SelfRightingController, controller_interface::ControllerInterface)
