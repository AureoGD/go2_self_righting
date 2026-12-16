// Runs the self-righting from recorded fallen poses and counts the successes.
// It is the run_tests.py of the Python controller, with the C++ one.

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <exception>
#include <fstream>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "go2_sim.hpp"
#include "self_righting_fsm/self_righting_fsm.hpp"

using namespace self_righting;

namespace
{

constexpr int MAX_STEPS = 1200;
constexpr int SETTLE_STEPS = 100;  // the robot falls and settles before the FSM starts

const char * USAGE =
    "usage: run_tests [--poses N] [--friction F] [--pose I] [--estimator 1] [--noise S] [--delay D] [--scene FILE]\n"
    "  --poses N     run N of the poses, equally spaced (default: 40)\n"
    "  --pose I      run only pose I and print every change of mode\n"
    "  --friction F  of everything (default: the values of the scene)\n"
    "  --estimator 1 control with the estimated state instead of the exact one\n"
    "  --noise S     of the sensors. 1: what we expect from the robot (default: 0)\n"
    "  --delay D     PD at 500 Hz, applied D ms later (default: 1 kHz without delay)\n"
    "  --scene FILE  MuJoCo model (default: the one of the Python simulator)\n";

struct Options
{
    int poses = 40;
    int pose = -1;
    double friction = -1.0;
    bool estimator = false;
    double noise = 0.0;
    std::string scene = SCENE_FILE;
    int delay = -1;  // ms, negative: ideal PD
};

// Errors of the estimator from the first step of the FSM to the end
struct Errors
{
    int steps = 0;
    double height = 0.0;       // m, sum of squares
    double velocity = 0.0;     // m/s, sum of squares
    double max_velocity = 0.0;
    int missed_contacts = 0;   // feet with force and without estimated contact
    int false_contacts = 0;

    void add(const Go2Sim & sim, const RobotState & exact, const RobotState & estimated)
    {
        ++steps;
        const double error = (estimated.base_velocity - exact.base_velocity).norm();
        height += std::pow(estimated.base_position.z() - (exact.base_position.z() - sim.floor_height()), 2);
        velocity += error * error;
        max_velocity = std::max(max_velocity, error);
        const std::array<double, 4> forces = sim.foot_forces();
        for (const Leg leg : LEGS)
        {
            missed_contacts += forces[leg] > 20.0 && !estimated.foot_contact[leg];
            false_contacts += forces[leg] == 0.0 && estimated.foot_contact[leg];
        }
    }

    void add(const Errors & other)
    {
        steps += other.steps;
        height += other.height;
        velocity += other.velocity;
        max_velocity = std::max(max_velocity, other.max_velocity);
        missed_contacts += other.missed_contacts;
        false_contacts += other.false_contacts;
    }
};

struct Result
{
    bool stood_up = false;
    double time = 0.0;  // s, simulated
    ModeId last_mode = ModeId::HOLD;
    int failed_mpcs = 0;
    int max_iterations = 0;  // of one MPC
    std::map<ModeId, Errors> errors;  // of the estimator
    std::string error;
};

Options read_options(int argc, char ** argv)
{
    Options options;
    for (int i = 1; i < argc; i += 2)
    {
        const std::string name = argv[i];
        if (i + 1 == argc)
        {
            throw std::invalid_argument("missing value of " + name);
        }
        const std::string value = argv[i + 1];
        if (name == "--poses") options.poses = std::stoi(value);
        else if (name == "--pose") options.pose = std::stoi(value);
        else if (name == "--friction") options.friction = std::stod(value);
        else if (name == "--estimator") options.estimator = std::stoi(value) != 0;
        else if (name == "--noise") options.noise = std::stod(value);
        else if (name == "--delay") options.delay = std::stoi(value);
        else if (name == "--scene") options.scene = value;
        else throw std::invalid_argument("unknown option " + name);
    }
    return options;
}

std::vector<StartPose> read_poses()
{
    std::ifstream in(POSES_FILE);
    std::vector<StartPose> poses;
    StartPose pose;
    while (in >> pose.yaw)
    {
        for (double & q : pose.q)
        {
            in >> q;
        }
        if (!in)
        {
            throw std::runtime_error("incomplete line in " POSES_FILE);
        }
        poses.push_back(pose);
    }
    if (poses.empty())
    {
        throw std::runtime_error("no poses in " POSES_FILE);
    }
    return poses;
}

Result run(const StartPose & pose, unsigned seed, const Options & options)
{
    const bool print = options.pose >= 0;
    Go2Sim sim(options.scene, URDF_FILE, options.friction);
    StateEstimator estimator(URDF_FILE);
    sim.set_noise(options.noise, seed);
    if (options.delay >= 0)
    {
        sim.use_robot_timing(options.delay);
    }
    sim.on_sensors([&](const SensorData & sensors) { estimator.update(sensors, SENSOR_PERIOD); });
    Scheduler scheduler(URDF_FILE);
    SelfRightingFsm fsm;
    Result result;

    sim.reset(pose);
    scheduler.reset(pose.q);
    const double start = sim.time();

    for (int step = 0; step < MAX_STEPS && !fsm.finished(); ++step)
    {
        const RobotState exact = sim.state();
        const RobotState state = options.estimator ? estimator.state() : exact;
        if (step >= SETTLE_STEPS)
        {
            const ModeId before = fsm.mode();
            fsm.update(state, scheduler.model(), scheduler.status());
            if (print && fsm.mode() != before)
            {
                std::cout << sim.time() - start << " s: mode " << static_cast<int>(fsm.mode())
                          << "\n";
            }
        }
        if (step >= SETTLE_STEPS)
        {
            result.errors[fsm.mode()].add(sim, exact, estimator.state());
        }
        sim.step(scheduler.step(state, fsm.mode()));

        result.max_iterations = std::max(result.max_iterations, scheduler.status().iterations);
        if (scheduler.status().solver == SolverStatus::FAILED)
        {
            ++result.failed_mpcs;
        }
    }

    result.stood_up = fsm.finished() && sim.upright();
    result.time = sim.time() - start;
    result.last_mode = fsm.mode();
    return result;
}

// Runs all poses, one thread per processor
std::vector<Result> run_all(const std::vector<StartPose> & poses, const Options & options)
{
    std::vector<Result> results(poses.size());
    std::atomic<std::size_t> next{0};
    const auto work = [&]
    {
        for (std::size_t i = next++; i < poses.size(); i = next++)
        {
            try
            {
                results[i] = run(poses[i], static_cast<unsigned>(i), options);
            }
            catch (const std::exception & error)
            {
                results[i].error = error.what();
            }
        }
    };

    std::vector<std::thread> threads;
    const std::size_t processors = std::max(1u, std::thread::hardware_concurrency());
    for (std::size_t i = 0; i < std::min(processors, poses.size()); ++i)
    {
        threads.emplace_back(work);
    }
    for (std::thread & thread : threads)
    {
        thread.join();
    }
    return results;
}

}  // namespace

int main(int argc, char ** argv)
try
{
    const Options options = read_options(argc, argv);
    const std::vector<StartPose> all = read_poses();
    const int total = static_cast<int>(all.size());

    std::vector<int> chosen;
    if (options.pose >= 0)
    {
        chosen.push_back(options.pose);
    }
    else
    {
        const int spacing = std::max(1, total / std::max(1, options.poses));
        for (int i = 0; i < options.poses && i * spacing < total; ++i)
        {
            chosen.push_back(i * spacing);
        }
    }
    std::vector<StartPose> poses;
    for (const int i : chosen)
    {
        poses.push_back(all.at(i));
    }

    const std::vector<Result> results = run_all(poses, options);

    std::vector<double> times;
    std::map<int, std::vector<int>> stuck;  // poses that failed in each mode
    int failed_mpcs = 0;
    int max_iterations = 0;
    for (std::size_t i = 0; i < results.size(); ++i)
    {
        const Result & result = results[i];
        failed_mpcs += result.failed_mpcs;
        max_iterations = std::max(max_iterations, result.max_iterations);
        if (!result.error.empty())
        {
            std::cout << "pose " << chosen[i] << ": " << result.error << "\n";
        }
        if (result.stood_up)
        {
            times.push_back(result.time);
        }
        else
        {
            stuck[static_cast<int>(result.last_mode)].push_back(chosen[i]);
        }
    }
    for (const auto & [mode, failed] : stuck)
    {
        std::cout << "stuck in mode " << mode << ": " << failed.size() << " (poses";
        for (std::size_t i = 0; i < std::min<std::size_t>(failed.size(), 10); ++i)
        {
            std::cout << " " << failed[i];
        }
        std::cout << (failed.size() > 10 ? " ...)\n" : ")\n");
    }

    std::cout << "stood up: " << times.size() << "/" << results.size();
    if (!times.empty())
    {
        std::sort(times.begin(), times.end());
        const std::size_t middle = times.size() / 2;
        const double median =
            times.size() % 2 ? times[middle] : 0.5 * (times[middle - 1] + times[middle]);
        std::cout << ", simulated time: median " << median << " s, longest " << times.back()
                  << " s";
    }
    std::cout << "\nMPCs without solution: " << failed_mpcs
              << ", most iterations of one MPC: " << max_iterations << "\n";

    std::map<ModeId, Errors> errors;
    for (const Result & result : results)
    {
        for (const auto & [mode, error] : result.errors)
        {
            errors[mode].add(error);
        }
    }
    std::cout << "estimator, RMS errors:\n";
    for (const auto & [mode, error] : errors)
    {
        std::printf("  mode %2d: height %4.1f mm, velocity %4.1f cm/s (max %3.0f), feet: "
                    "missed %.1f%%, false %.1f%%\n",
            static_cast<int>(mode), 1e3 * std::sqrt(error.height / error.steps),
            1e2 * std::sqrt(error.velocity / error.steps), 1e2 * error.max_velocity,
            25.0 * error.missed_contacts / error.steps, 25.0 * error.false_contacts / error.steps);
    }
    return !results.empty() && times.size() == results.size() ? 0 : 1;
}
catch (const std::exception & error)
{
    std::cerr << error.what() << "\n" << USAGE;
    return 2;
}
