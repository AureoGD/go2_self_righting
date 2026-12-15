// Compares RobotModel with the Python PinocchioEngine on states recorded from
// self-righting runs. Data: reference/python_rgc_mpc/export_test_data.py

#include <fstream>

#include "self_righting_core/robot_model.hpp"
#include "test_data.hpp"

using namespace self_righting;

TEST(RobotModel, MatchesPython)
{
    std::ifstream in(DATA_DIR "/robot_model.txt");
    ASSERT_TRUE(in);

    RobotModel model(URDF_FILE);

    EXPECT_NEAR(model.mass(), (read<1, 1>(in)(0)), TOLERANCE);
    expect_near(model.q_min(), read<12, 1>(in), "q_min");
    expect_near(model.q_max(), read<12, 1>(in), "q_max");
    expect_near(model.torque_max(), read<12, 1>(in), "torque_max");

    int count = 0;
    in >> count;
    ASSERT_GT(count, 0);

    for (int i = 0; i < count; ++i)
    {
        SCOPED_TRACE("state " + std::to_string(i));

        model.update(read_state(in));

        expect_near(model.base_rotation(), read<3, 3>(in), "base rotation");
        expect_near(model.com(), read<3, 1>(in), "CoM");
        expect_near(model.com_velocity(), read<3, 1>(in), "CoM velocity");
        expect_near(model.centroidal_inertia(), read<3, 3>(in), "centroidal inertia");
        expect_near(model.com_jacobian(), read<3, 12>(in), "CoM Jacobian");
        expect_near(model.gravity(), read<12, 1>(in), "gravity");

        for (const Leg leg : LEGS)
        {
            SCOPED_TRACE("leg " + std::to_string(leg));
            for (const Part part : {Part::HIP, Part::THIGH, Part::CALF, Part::FOOT})
            {
                expect_near(model.position(leg, part), read<3, 1>(in), "position");
                expect_near(model.jacobian(leg, part), read<3, 3>(in), "Jacobian");
            }
            const Eigen::Vector3d middle =
                0.5 * (model.position(leg, Part::CALF) + model.position(leg, Part::FOOT));
            expect_near(model.calf_point_jacobian(leg, middle), read<3, 3>(in), "point Jacobian");
        }
    }
    ASSERT_TRUE(in) << "data file is shorter than expected";
}

TEST(RobotModel, RejectsMissingFile)
{
    EXPECT_ANY_THROW(RobotModel("does_not_exist.urdf"));
}
