// Runs the self-righting from recorded fallen poses and counts the successes.
// It is the run_tests.py of the Python controller, with the C++ one.

#include <algorithm>
#include <atomic>
#include <cmath>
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
    "usage: run_tests [--poses N] [--friction F] [--pose I]\n"
    "  --poses N     run N of the poses, equally spaced (default: 40)\n"
    "  --pose I      run only pose I and print every change of mode\n"
    "  --friction F  of everything (default: the values of the scene)\n";

struct Options
{
    int poses = 40;
    int pose = -1;
    double friction = -1.0;
};

struct Result
{
    bool stood_up = false;
    double time = 0.0;  // s, simulated
    ModeId last_mode = ModeId::HOLD;
    int failed_mpcs = 0;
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

Result run(const StartPose & pose, double friction, bool print)
{
    Go2Sim sim(SCENE_FILE, URDF_FILE, friction);
    Scheduler scheduler(URDF_FILE);
    SelfRightingFsm fsm;
    Result result;

    sim.reset(pose);
    scheduler.reset(pose.q);
    const double start = sim.time();

    for (int step = 0; step < MAX_STEPS && !fsm.finished(); ++step)
    {
        const RobotState state = sim.state();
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
        sim.step(scheduler.step(state, fsm.mode()));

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
std::vector<Result> run_all(const std::vector<StartPose> & poses, double friction, bool print)
{
    std::vector<Result> results(poses.size());
    std::atomic<std::size_t> next{0};
    const auto work = [&]
    {
        for (std::size_t i = next++; i < poses.size(); i = next++)
        {
            try
            {
                results[i] = run(poses[i], friction, print);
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

    const std::vector<Result> results = run_all(poses, options.friction, options.pose >= 0);

    std::vector<double> times;
    std::map<int, std::vector<int>> stuck;  // poses that failed in each mode
    int failed_mpcs = 0;
    for (std::size_t i = 0; i < results.size(); ++i)
    {
        const Result & result = results[i];
        failed_mpcs += result.failed_mpcs;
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
    std::cout << "\nMPCs without solution: " << failed_mpcs << "\n";
    return !results.empty() && times.size() == results.size() ? 0 : 1;
}
catch (const std::exception & error)
{
    std::cerr << error.what() << "\n" << USAGE;
    return 2;
}
