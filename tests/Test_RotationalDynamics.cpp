#include "RotationalDynamics.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <numbers>
#include <stdexcept>

namespace
{

constexpr double infinity = std::numeric_limits<double>::infinity();
constexpr double quietNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double nonpositiveOrNonfinite[] = {0.0, -1.0, infinity, -infinity, quietNaN};

TEST(RotationalDynamicsTest, RejectsNonpositiveOrNonfiniteMomentOfInertia)
{
    for (double inertia : nonpositiveOrNonfinite)
    {
        EXPECT_THROW(RotationalDynamics{inertia}, std::invalid_argument) << "inertia = " << inertia;
    }
}

TEST(RotationalDynamicsTest, RejectsNonpositiveOrNonfiniteDt)
{
    RotationalDynamics dynamics{1.0};
    for (double dt : nonpositiveOrNonfinite)
    {
        EXPECT_THROW(dynamics.update(1.0, dt), std::invalid_argument) << "dt = " << dt;
    }
}

TEST(RotationalDynamicsTest, RejectsNonfiniteTorque)
{
    RotationalDynamics dynamics{1.0};
    for (double torque : {infinity, -infinity, quietNaN})
    {
        EXPECT_THROW(dynamics.update(torque, 0.1), std::invalid_argument) << "torque = " << torque;
    }
}

TEST(RotationalDynamicsTest, AcceptsFiniteTorqueOfEitherSignAndZero)
{
    RotationalDynamics dynamics{1.0};
    for (double torque : {-1.0, 0.0, 1.0})
    {
        EXPECT_NO_THROW(dynamics.update(torque, 0.1)) << "torque = " << torque;
    }
}

TEST(RotationalDynamicsTest, ZeroTorqueKeepsBodyAtRest)
{
    RotationalDynamics dynamics{2.0};
    for (int step = 0; step < 4; ++step)
    {
        dynamics.update(0.0, 0.25);
        EXPECT_DOUBLE_EQ(dynamics.getAngle(), 0.0);
        EXPECT_DOUBLE_EQ(dynamics.getAngularVelocity(), 0.0);
        EXPECT_DOUBLE_EQ(dynamics.getAngularAcceleration(), 0.0);
    }
}

TEST(RotationalDynamicsTest, ConstantPositiveTorqueIncreasesAngularVelocity)
{
    RotationalDynamics dynamics{2.0};
    for (int step = 1; step <= 4; ++step)
    {
        dynamics.update(4.0, 0.25);
        EXPECT_DOUBLE_EQ(dynamics.getAngularVelocity(), 0.5 * step);
    }
}

TEST(RotationalDynamicsTest, ConstantNegativeTorqueDecreasesAngularVelocityFromRest)
{
    RotationalDynamics dynamics{2.0};
    for (int step = 1; step <= 4; ++step)
    {
        dynamics.update(-4.0, 0.25);
        EXPECT_DOUBLE_EQ(dynamics.getAngularVelocity(), -0.5 * step);
    }
}

TEST(RotationalDynamicsTest, ZeroTorquePreservesAngularVelocityAfterAcceleration)
{
    RotationalDynamics dynamics{2.0};
    dynamics.update(4.0, 0.25);
    const double velocity = dynamics.getAngularVelocity();
    ASSERT_GT(velocity, 0.0);

    for (int step = 0; step < 4; ++step)
    {
        dynamics.update(0.0, 0.25);
        EXPECT_DOUBLE_EQ(dynamics.getAngularAcceleration(), 0.0);
        EXPECT_DOUBLE_EQ(dynamics.getAngularVelocity(), velocity);
    }
}

TEST(RotationalDynamicsTest, DoublingMomentOfInertiaHalvesAngularAcceleration)
{
    RotationalDynamics original{2.0};
    RotationalDynamics doubled{4.0};
    original.update(4.0, 0.25);
    doubled.update(4.0, 0.25);

    EXPECT_DOUBLE_EQ(original.getAngularAcceleration(), 2.0);
    EXPECT_DOUBLE_EQ(doubled.getAngularAcceleration(), original.getAngularAcceleration() / 2.0);
}

TEST(RotationalDynamicsTest, ResetClearsAngleVelocityAndAcceleration)
{
    RotationalDynamics dynamics{2.0};
    dynamics.update(4.0, 0.25);
    ASSERT_GT(dynamics.getAngle(), 0.0);
    ASSERT_GT(dynamics.getAngularVelocity(), 0.0);
    ASSERT_GT(dynamics.getAngularAcceleration(), 0.0);

    dynamics.reset();

    EXPECT_DOUBLE_EQ(dynamics.getAngle(), 0.0);
    EXPECT_DOUBLE_EQ(dynamics.getAngularVelocity(), 0.0);
    EXPECT_DOUBLE_EQ(dynamics.getAngularAcceleration(), 0.0);
}

TEST(RotationalDynamicsTest, IntegratesAngleUsingSemiImplicitEuler)
{
    RotationalDynamics dynamics{2.0};

    dynamics.update(4.0, 0.25);

    EXPECT_DOUBLE_EQ(dynamics.getAngle(), 0.125);

    dynamics.update(4.0, 0.25);

    EXPECT_DOUBLE_EQ(dynamics.getAngle(), 0.375);

    dynamics.update(4.0, 0.25);

    EXPECT_DOUBLE_EQ(dynamics.getAngle(), 0.750);
}

TEST(RotationalDynamicsTest, AngleAdvancesAtConstantVelocityWhileCoasting)
{
    RotationalDynamics dynamics{2.0};
    dynamics.update(4.0, 0.25);
    const double initialAngle = dynamics.getAngle();
    const double velocity = dynamics.getAngularVelocity();
    ASSERT_GT(velocity, 0.0);

    constexpr double dt = 0.5;
    for (int step = 1; step <= 4; ++step)
    {
        dynamics.update(0.0, dt);
        EXPECT_DOUBLE_EQ(dynamics.getAngle(), initialAngle + velocity * dt * step);
    }
}

TEST(RotationalDynamicsTest, ResetPreservesMomentOfInertia)
{
    RotationalDynamics dynamics{2.5};
    dynamics.update(5.0, 0.25);

    dynamics.reset();

    EXPECT_DOUBLE_EQ(dynamics.getMomentOfInertia(), 2.5);
    dynamics.update(5.0, 0.25);
    EXPECT_DOUBLE_EQ(dynamics.getAngularAcceleration(), 2.0);
}

TEST(RotationalDynamicsTest, InvalidUpdatePreservesState)
{
    RotationalDynamics dynamics{2.0};
    dynamics.update(4.0, 0.25);
    const auto before = dynamics;

    const auto expectRejectedUpdate = [&](double torque, double dt)
    {
        SCOPED_TRACE(testing::Message() << "torque = " << torque << ", dt = " << dt);
        EXPECT_THROW(dynamics.update(torque, dt), std::invalid_argument);
        EXPECT_EQ(dynamics.getAngle(), before.getAngle());
        EXPECT_EQ(dynamics.getAngularVelocity(), before.getAngularVelocity());
        EXPECT_EQ(dynamics.getAngularAcceleration(), before.getAngularAcceleration());
        EXPECT_EQ(dynamics.getMomentOfInertia(), before.getMomentOfInertia());
    };

    for (double dt : nonpositiveOrNonfinite)
    {
        expectRejectedUpdate(-1.0, dt);
    }
    for (double torque : {infinity, -infinity, quietNaN})
    {
        expectRejectedUpdate(torque, 0.25);
    }
}

TEST(RotationalDynamicsTest, AngleContinuesBeyondFullRevolutions)
{
    RotationalDynamics dynamics{1.0};
    constexpr double quarterTurn = std::numbers::pi / 2.0;
    dynamics.update(quarterTurn, 1.0);

    for (int step = 2; step <= 9; ++step)
    {
        dynamics.update(0.0, 1.0);
        EXPECT_DOUBLE_EQ(dynamics.getAngle(), step * quarterTurn);
    }
}

} // namespace
