#include "RotationalDynamics.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

namespace {

constexpr double infinity = std::numeric_limits<double>::infinity();
constexpr double quietNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double nonpositiveOrNonfinite[] = {0.0, -1.0, infinity, -infinity, quietNaN};

TEST(RotationalDynamicsTest, RejectsNonpositiveOrNonfiniteMomentOfInertia) {
    for (double inertia : nonpositiveOrNonfinite) {
        EXPECT_THROW(RotationalDynamics{inertia}, std::invalid_argument) << "inertia = " << inertia;
    }
}

TEST(RotationalDynamicsTest, RejectsNonpositiveOrNonfiniteDt) {
    RotationalDynamics dynamics{1.0};
    for (double dt : nonpositiveOrNonfinite) {
        EXPECT_THROW(dynamics.update(1.0, dt), std::invalid_argument) << "dt = " << dt;
    }
}

TEST(RotationalDynamicsTest, RejectsNonfiniteTorque) {
    RotationalDynamics dynamics{1.0};
    for (double torque : {infinity, -infinity, quietNaN}) {
        EXPECT_THROW(dynamics.update(torque, 0.1), std::invalid_argument) << "torque = " << torque;
    }
}

TEST(RotationalDynamicsTest, AcceptsFiniteTorqueOfEitherSignAndZero) {
    RotationalDynamics dynamics{1.0};
    for (double torque : {-1.0, 0.0, 1.0}) {
        EXPECT_NO_THROW(dynamics.update(torque, 0.1)) << "torque = " << torque;
    }
}

TEST(RotationalDynamicsTest, ZeroTorqueKeepsBodyAtRest) {
    RotationalDynamics dynamics{2.0};
    for (int step = 0; step < 4; ++step) {
        dynamics.update(0.0, 0.25);
        EXPECT_DOUBLE_EQ(dynamics.getAngle(), 0.0);
        EXPECT_DOUBLE_EQ(dynamics.getAngularVelocity(), 0.0);
        EXPECT_DOUBLE_EQ(dynamics.getAngularAcceleration(), 0.0);
    }
}

TEST(RotationalDynamicsTest, ConstantPositiveTorqueIncreasesAngularVelocity) {
    RotationalDynamics dynamics{2.0};
    for (int step = 1; step <= 4; ++step) {
        dynamics.update(4.0, 0.25);
        EXPECT_DOUBLE_EQ(dynamics.getAngularVelocity(), 0.5 * step);
    }
}

TEST(RotationalDynamicsTest, ConstantNegativeTorqueDecreasesAngularVelocityFromRest) {
    RotationalDynamics dynamics{2.0};
    for (int step = 1; step <= 4; ++step) {
        dynamics.update(-4.0, 0.25);
        EXPECT_DOUBLE_EQ(dynamics.getAngularVelocity(), -0.5 * step);
    }
}

TEST(RotationalDynamicsTest, ZeroTorquePreservesAngularVelocityAfterAcceleration) {
    RotationalDynamics dynamics{2.0};
    dynamics.update(4.0, 0.25);
    const double velocity = dynamics.getAngularVelocity();
    ASSERT_GT(velocity, 0.0);

    for (int step = 0; step < 4; ++step) {
        dynamics.update(0.0, 0.25);
        EXPECT_DOUBLE_EQ(dynamics.getAngularAcceleration(), 0.0);
        EXPECT_DOUBLE_EQ(dynamics.getAngularVelocity(), velocity);
    }
}

TEST(RotationalDynamicsTest, DoublingMomentOfInertiaHalvesAngularAcceleration) {
    RotationalDynamics original{2.0};
    RotationalDynamics doubled{4.0};
    original.update(4.0, 0.25);
    doubled.update(4.0, 0.25);

    EXPECT_DOUBLE_EQ(original.getAngularAcceleration(), 2.0);
    EXPECT_DOUBLE_EQ(doubled.getAngularAcceleration(), original.getAngularAcceleration() / 2.0);
}

TEST(RotationalDynamicsTest, ResetClearsAngleVelocityAndAcceleration) {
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

}  // namespace
