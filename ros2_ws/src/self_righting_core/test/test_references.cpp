// Compares the references with the Python ones.

#include <fstream>

#include "self_righting_core/references.hpp"
#include "self_righting_core/swing_planner.hpp"
#include "test_data.hpp"

using namespace self_righting;

TEST(References, OrientationMatchesPython)
{
    std::ifstream in(DATA_DIR "/orientation_reference.txt");
    ASSERT_TRUE(in);

    int cases = 0;
    in >> cases;
    ASSERT_GT(cases, 0);
    for (int i = 0; i < cases; ++i)
    {
        SCOPED_TRACE("case " + std::to_string(i));
        const Points points = read_points(in);
        const Eigen::Quaterniond current(Eigen::Vector4d(read<4, 1>(in)));

        const Eigen::Vector3d normal = plane_normal(points);
        expect_near(normal, read<3, 1>(in), "normal");
        expect_near(
            orientation_reference(current, normal).coeffs(), read<4, 1>(in), "on the plane");
        expect_near(orientation_reference(current).coeffs(), read<4, 1>(in), "on flat ground");
    }
    ASSERT_TRUE(in) << "data file is shorter than expected";
}

TEST(References, SwingPlannerMatchesPython)
{
    std::ifstream in(DATA_DIR "/swing_planner.txt");
    ASSERT_TRUE(in);

    int sequences = 0;
    in >> sequences;
    ASSERT_GT(sequences, 0);
    for (int i = 0; i < sequences; ++i)
    {
        int steps = 0;
        in >> steps;
        SwingPlanner planner(20, 0.01);

        for (int step = 0; step < steps; ++step)
        {
            SCOPED_TRACE("sequence " + std::to_string(i) + ", step " + std::to_string(step));
            const Points contacts = read_points(in);
            const Eigen::Vector3d front_foot = read<3, 1>(in);
            const Eigen::Vector3d rear_foot = read<3, 1>(in);
            planner.update(contacts, front_foot, rear_foot);

            expect_near(planner.front_reference(), read<20, 3>(in), "front reference");
            expect_near(planner.rear_reference(), read<20, 3>(in), "rear reference");
            expect_near(planner.front_error(), read<3, 1>(in), "front error");
            expect_near(planner.rear_error(), read<3, 1>(in), "rear error");
        }
    }
    ASSERT_TRUE(in) << "data file is shorter than expected";
}
