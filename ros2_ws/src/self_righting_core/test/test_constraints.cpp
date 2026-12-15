// Compares the constraints with the Python ones.

#include <fstream>

#include "self_righting_core/capture_point.hpp"
#include "self_righting_core/constraints.hpp"
#include "test_data.hpp"

using namespace self_righting;

namespace
{

Points read_points(std::istream & in)
{
    int count = 0;
    in >> count;
    Points points(count);
    for (Eigen::Vector3d & point : points)
    {
        point = read<3, 1>(in);
    }
    return points;
}

// Python may start the polygon at another corner, so each expected edge is
// looked up among all the edges.
void expect_same_edges(const HalfPlanes & actual, std::istream & in)
{
    int edges = 0;
    in >> edges;
    ASSERT_EQ((actual.b.array() < 1e9).count(), edges);

    for (int i = 0; i < edges; ++i)
    {
        const Eigen::Vector3d expected = read<3, 1>(in);  // A, b
        double error = 1e9;
        for (int j = 0; j < edges; ++j)
        {
            const Eigen::Vector3d edge(actual.A(j, 0), actual.A(j, 1), actual.b[j]);
            error = std::min(error, (edge - expected).cwiseAbs().maxCoeff());
        }
        EXPECT_LT(error, TOLERANCE) << "edge " << i;
    }
}

}  // namespace

TEST(Constraints, ContactsMatchPython)
{
    std::ifstream in(DATA_DIR "/contacts.txt");
    ASSERT_TRUE(in);

    int cases = 0;
    in >> cases;
    ASSERT_GT(cases, 0);
    for (int i = 0; i < cases; ++i)
    {
        SCOPED_TRACE("case " + std::to_string(i));
        const Points contacts = read_points(in);
        const Eigen::Vector3d forward = read<3, 1>(in);

        HalfPlanes polygon;
        ASSERT_TRUE(support_polygon(contacts, polygon));
        EXPECT_EQ(polygon.A.rows(), static_cast<int>(contacts.size()));
        expect_same_edges(polygon, in);

        HalfPlanes hexagon;
        ASSERT_TRUE(support_hexagon(contacts, hexagon));
        const Eigen::Matrix<double, 6, 3> expected = read<6, 3>(in);
        expect_near(hexagon.A, expected.leftCols<2>(), "hexagon A");
        expect_near(hexagon.b, expected.col(2), "hexagon b");

        for (const ContactFrame & frame : contact_frames(contacts, forward))
        {
            expect_near(friction_pyramid(frame, 0.8 / std::sqrt(2.0)), read<5, 3>(in), "friction");
        }
    }
    ASSERT_TRUE(in) << "data file is shorter than expected";
}

TEST(Constraints, CalfDistancesMatchPython)
{
    std::ifstream in(DATA_DIR "/calf_distances.txt");
    ASSERT_TRUE(in);
    RobotModel model(URDF_FILE);

    int cases = 0;
    in >> cases;
    ASSERT_GT(cases, 0);
    for (int i = 0; i < cases; ++i)
    {
        SCOPED_TRACE("case " + std::to_string(i));
        model.update(read_state(in));
        const CalfDistances calves = calf_distances(model);
        expect_near(calves.jacobian, read<6, 12>(in), "jacobian");
        expect_near(calves.distance, read<6, 1>(in), "distance");
    }
    ASSERT_TRUE(in) << "data file is shorter than expected";
}

TEST(Constraints, CapturePointMatchesPython)
{
    std::ifstream in(DATA_DIR "/capture_point.txt");
    ASSERT_TRUE(in);

    int sequences = 0;
    in >> sequences;
    ASSERT_GT(sequences, 0);
    for (int i = 0; i < sequences; ++i)
    {
        int side = 0;
        int steps = 0;
        in >> side >> steps;
        CapturePoint capture_point(side == 0 ? Side::CW : Side::CCW);

        for (int step = 0; step < steps; ++step)
        {
            SCOPED_TRACE("sequence " + std::to_string(i) + ", step " + std::to_string(step));
            const Eigen::Vector3d front = read<3, 1>(in);
            const Eigen::Vector3d rear = read<3, 1>(in);
            const Eigen::Vector3d com = read<3, 1>(in);
            const Eigen::Vector3d com_velocity = read<3, 1>(in);
            ASSERT_TRUE(capture_point.update(front, rear, com, com_velocity));

            expect_near(capture_point.normal(), read<3, 1>(in), "normal");
            expect_near(
                capture_point.normal() / capture_point.omega_0(), read<3, 1>(in), "velocity row");
            EXPECT_NEAR(capture_point.lower_bound(), (read<1, 1>(in)(0)), TOLERANCE);
            EXPECT_EQ(capture_point.cp_crossed(), (read<1, 1>(in)(0)) > 0.5);
            EXPECT_EQ(capture_point.com_crossed(), (read<1, 1>(in)(0)) > 0.5);
        }
    }
    ASSERT_TRUE(in) << "data file is shorter than expected";
}

TEST(Constraints, RejectDegenerateContacts)
{
    const Points line = {{0.0, 0.0, 0.0}, {0.1, 0.1, 0.0}, {0.2, 0.2, 0.1}, {0.3, 0.3, 0.0}};
    HalfPlanes region;
    EXPECT_FALSE(support_polygon(line, region));
    EXPECT_FALSE(support_hexagon(line, region));

    const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
    EXPECT_FALSE(CapturePoint(Side::CW).update(zero, Eigen::Vector3d::UnitZ(), zero, zero));
}
