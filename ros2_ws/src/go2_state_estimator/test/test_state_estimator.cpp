#include <cmath>

#include <gtest/gtest.h>

#include "go2_state_estimator/state_estimator.hpp"

using namespace self_righting;

namespace
{

constexpr double DT = 0.002;

// The robot at rest, feet or back on the floor
SensorData at_rest(double roll)
{
    SensorData sensors;
    sensors.orientation = Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
    sensors.accelerometer = sensors.orientation.inverse() * Eigen::Vector3d(0.0, 0.0, 9.81);
    sensors.q << 0.0, 0.8, -1.6, 0.0, 0.8, -1.6, 0.0, 0.8, -1.6, 0.0, 0.8, -1.6;
    return sensors;
}

}  // namespace

TEST(StateEstimator, HeightStandingAndUpsideDown)
{
    StateEstimator estimator(URDF_FILE);
    estimator.update(at_rest(0.0), DT);
    // Two links of 0.213 m at 0.8 rad, and the radius of the foot (2 mm off the axis)
    EXPECT_NEAR(estimator.state().base_position.z(), 2.0 * 0.213 * std::cos(0.8) + 0.022, 2e-3);

    estimator.reset();
    estimator.update(at_rest(M_PI), DT);
    EXPECT_NEAR(estimator.state().base_position.z(), 0.0875, 1e-3);  // top of the head
}

TEST(StateEstimator, RestHasNoVelocityEvenWithAccelerometerBias)
{
    StateEstimator estimator(URDF_FILE);
    SensorData sensors = at_rest(0.0);
    sensors.accelerometer.x() += 0.2;
    for (int i = 0; i < 2000; ++i)
    {
        estimator.update(sensors, DT);
    }
    EXPECT_LT(estimator.state().base_velocity.norm(), 0.03);
}

TEST(StateEstimator, KeepsTheSignOfTheQuaternion)
{
    StateEstimator estimator(URDF_FILE);
    SensorData sensors = at_rest(0.3);
    const Eigen::Quaterniond first = estimator.update(sensors, DT).orientation;
    sensors.orientation.coeffs() *= -1.0;
    EXPECT_TRUE(estimator.update(sensors, DT).orientation.isApprox(first));
}

TEST(StateEstimator, FootForceFromTheTorque)
{
    StateEstimator estimator(URDF_FILE);
    SensorData sensors = at_rest(0.0);

    // Leg straight below the hip: a vertical force F needs only the torque
    // F * l * sin(angle) in the calf, and nothing in the thigh.
    const double force = 40.0;
    sensors.torque[3 * RL + 2] = force * 0.213 * std::sin(0.8);
    for (int i = 0; i < 100; ++i)
    {
        estimator.update(sensors, DT);
    }
    EXPECT_NEAR(estimator.foot_forces()[RL], force, 8.0);  // the weight of the leg is extra
    EXPECT_TRUE(estimator.state().foot_contact[RL]);
    EXPECT_FALSE(estimator.state().foot_contact[FR]);
}

// The floor plane, from the face of the robot under the CoM
namespace
{

// Rest on a plane tilted by `roll` about x, with the four feet loaded
SensorData at_rest_loaded(double roll)
{
    SensorData sensors = at_rest(roll);
    for (const Leg leg : LEGS)
    {
        sensors.torque[3 * leg + 2] = 40.0 * 0.213 * std::sin(0.8);
    }
    return sensors;
}

}  // namespace

TEST(StateEstimator, FloorPlaneOnASlope)
{
    const double slope = 15.0 * M_PI / 180.0;
    for (const double roll : {slope, M_PI + slope})  // standing, and on the back
    {
        StateEstimator estimator(URDF_FILE);
        const SensorData sensors = at_rest_loaded(roll);
        for (int i = 0; i < 1000; ++i)
        {
            estimator.update(sensors, DT);
        }
        EXPECT_LT(estimator.state().base_velocity.norm(), 0.03);
        // In the body frame: standing, the plane of the feet; on the back, the
        // face through the top of the head and the rear of the body, tilted about
        // 4 degrees in pitch but not in roll.
        const Eigen::Vector3d body = sensors.orientation.inverse() * estimator.floor_normal();
        if (roll < M_PI)
        {
            EXPECT_GT(body.z(), std::cos(0.5 * M_PI / 180.0));
            for (const Leg leg : LEGS)
            {
                EXPECT_TRUE(estimator.state().foot_contact[leg]) << "leg " << leg;
            }
        }
        else
        {
            EXPECT_NEAR(body.y(), 0.0, 1e-3);
            EXPECT_LT(body.z(), -std::cos(6.0 * M_PI / 180.0));
        }
    }
}

TEST(StateEstimator, FloorPlaneOnFlatGround)
{
    StateEstimator estimator(URDF_FILE);
    const SensorData sensors = at_rest_loaded(0.0);
    for (int i = 0; i < 1000; ++i)
    {
        estimator.update(sensors, DT);
    }
    EXPECT_GT(estimator.floor_normal().z(), std::cos(0.5 * M_PI / 180.0));
}
