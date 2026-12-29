// Measures the time from a /lowstate to the first /lowcmd calculated with it.
//
// This node takes the place of the robot: do NOT run it with the simulator or
// the robot on. Each /lowstate has a different joint velocity, and with kd = 1
// the torque of /lowcmd tells which one was used.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "unitree_go/msg/low_cmd.hpp"
#include "unitree_go/msg/low_state.hpp"

using Clock = std::chrono::steady_clock;
using unitree_go::msg::LowCmd;
using unitree_go::msg::LowState;

namespace
{

constexpr int CODES = 100;      // different velocities, then they repeat
constexpr double STEP = 0.1;    // rad/s, between two of them
constexpr int WARM_UP = 500;    // messages
constexpr int MESSAGES = 10000; // 20 s

double milliseconds(Clock::duration duration)
{
    return std::chrono::duration<double, std::milli>(duration).count();
}

void print(const char * name, std::vector<double> & values)
{
    if (values.empty())
    {
        std::printf("%s: no data\n", name);
        return;
    }
    std::sort(values.begin(), values.end());
    const auto at = [&](double part) {
        return values[static_cast<std::size_t>(part * (values.size() - 1))];
    };
    std::printf("%s: median %.2f ms, 99%% %.2f ms, 99.9%% %.2f ms, worst %.2f ms (%zu)\n", name,
        at(0.5), at(0.99), at(0.999), values.back(), values.size());
}

}  // namespace

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<rclcpp::Node>("measure_delay");

    std::vector<Clock::time_point> sent(CODES);
    std::vector<double> delays;
    std::vector<double> periods;
    Clock::time_point last_command;
    double gravity = 0.0;  // torque for velocity zero
    bool calibrated = false;
    int last_code = -1;
    int count = 0;

    const auto state_pub =
        node->create_publisher<LowState>("/lowstate", rclcpp::QoS(1).reliable());
    const auto reference_pub =
        node->create_publisher<LowCmd>("/lowlvlctrl_ref", rclcpp::QoS(1).reliable());

    const auto command_sub = node->create_subscription<LowCmd>(
        "/lowcmd", rclcpp::QoS(1).best_effort(), [&](const LowCmd::SharedPtr msg) {
            const auto now = Clock::now();
            const double torque = msg->motor_cmd[0].tau;
            if (count < WARM_UP)  // velocity zero until here
            {
                gravity = torque;
                calibrated = calibrated || count > WARM_UP / 2;
                last_command = now;
                return;
            }
            periods.push_back(milliseconds(now - last_command));
            last_command = now;

            const int code = static_cast<int>(std::lround((gravity - torque) / STEP));
            if (calibrated && code > 0 && code < CODES && code != last_code)
            {
                last_code = code;
                delays.push_back(milliseconds(now - sent[code]));
            }
        });

    LowState state;
    state.imu_state.quaternion = {1.0f, 0.0f, 0.0f, 0.0f};
    LowCmd reference;
    for (auto & motor : reference.motor_cmd)
    {
        motor.kd = 1.0f;
    }

    const auto timer = node->create_wall_timer(std::chrono::milliseconds(2), [&] {
        const int code = count < WARM_UP ? 0 : count % CODES;
        if (count % 5 == 0)
        {
            reference_pub->publish(reference);  // 100 Hz, like the MPC
        }
        state.motor_state[0].dq = static_cast<float>(code * STEP);
        sent[code] = Clock::now();
        state_pub->publish(state);
        if (++count == MESSAGES)
        {
            rclcpp::shutdown();
        }
    });

    rclcpp::spin(node);
    print("delay from /lowstate to /lowcmd", delays);
    print("time between two /lowcmd", periods);
    return delays.empty() ? 1 : 0;
}
