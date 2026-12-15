// Compares build_gamma with the Python GammaBuilder, for the leg roles of every
// mode (CW and CCW) on every recorded state.

#include <fstream>

#include "self_righting_core/gamma_builder.hpp"
#include "self_righting_core/pseudo_inverse.hpp"
#include "test_data.hpp"

using namespace self_righting;

TEST(GammaBuilder, MatchesPython)
{
    std::ifstream in(DATA_DIR "/gamma_builder.txt");
    ASSERT_TRUE(in);
    RobotModel model(URDF_FILE);

    int cases = 0;
    in >> cases;
    ASSERT_GT(cases, 0);

    for (int i = 0; i < cases; ++i)
    {
        SCOPED_TRACE("case " + std::to_string(i));
        model.update(read_state(in));

        LegRoles roles;
        for (LegRole & role : roles)
        {
            int value = 0;
            in >> value;
            role = static_cast<LegRole>(value);
        }

        Gamma gamma;
        ASSERT_TRUE(build_gamma(model, roles, gamma));
        expect_near(gamma.gamma_l, read<12, 3>(in), "gamma_l");
        expect_near(gamma.gamma_a, read<12, 3>(in), "gamma_a");
        expect_near(gamma.contact_skew, read<12, 3>(in), "contact_skew");
        expect_near(gamma.contact_jacobian, read<12, 12>(in), "contact_jacobian");
        expect_near(gamma.torque_to_force, read<12, 12>(in), "torque_to_force");
    }
    ASSERT_TRUE(in) << "data file is shorter than expected";
}

TEST(GammaBuilder, ReportsDegenerateContact)
{
    RobotModel model(URDF_FILE);
    model.update(RobotState());  // all joints at zero: legs fully stretched

    Gamma gamma;
    LegRoles all_feet;
    all_feet.fill(LegRole::FOOT);
    EXPECT_FALSE(build_gamma(model, all_feet, gamma));
}

TEST(PseudoInverse, HandlesRankDeficientMatrix)
{
    Eigen::Matrix2d m;
    m << 2.0, 0.0, 0.0, 0.0;
    const PseudoInverse inverse = pseudo_inverse(m);
    EXPECT_EQ(inverse.rank, 1);
    expect_near(inverse.matrix, Eigen::Vector2d(0.5, 0.0).asDiagonal().toDenseMatrix(), "inverse");
    EXPECT_EQ(pseudo_inverse(Eigen::Matrix2d::Zero()).rank, 0);
}
