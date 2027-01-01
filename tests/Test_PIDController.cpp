#include "PIDController.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

namespace
{

constexpr PIDGains gains{2.0, 0.5, 0.125};
constexpr double infinity = std::numeric_limits<double>::infinity();
constexpr double quietNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double nonfinite[] = {infinity, -infinity, quietNaN};

TEST(PIDControllerTest, PreservesConfiguredGains)
{
    const PIDController controller{gains};
    const PIDGains stored = controller.getGains();

    EXPECT_EQ(stored.kp, gains.kp);
    EXPECT_EQ(stored.ki, gains.ki);
    EXPECT_EQ(stored.kd, gains.kd);
}

TEST(PIDControllerTest, PreservesSelectedDerivativeMode)
{
    for (auto mode : {DerivativeMode::OnError, DerivativeMode::OnMeasurement})
    {
        const PIDController controller{gains, mode};
        EXPECT_EQ(controller.getDerivativeMode(), mode);
    }
}

TEST(PIDControllerTest, DefaultsToDerivativeOnMeasurement)
{
    const PIDController controller{gains};
    EXPECT_EQ(controller.getDerivativeMode(), DerivativeMode::OnMeasurement);
}

TEST(PIDControllerTest, AcceptsZeroGains)
{
    const PIDController controller{PIDGains{0.0, 0.0, 0.0}};
    const PIDGains stored = controller.getGains();

    EXPECT_EQ(stored.kp, 0.0);
    EXPECT_EQ(stored.ki, 0.0);
    EXPECT_EQ(stored.kd, 0.0);
}

TEST(PIDControllerTest, RejectsNegativeOrNonfiniteGains)
{
    for (double invalid : {-0.5, infinity, -infinity, quietNaN})
    {
        SCOPED_TRACE(testing::Message() << "invalid gain = " << invalid);
        EXPECT_THROW(PIDController(PIDGains{invalid, gains.ki, gains.kd}), std::invalid_argument);
        EXPECT_THROW(PIDController(PIDGains{gains.kp, invalid, gains.kd}), std::invalid_argument);
        EXPECT_THROW(PIDController(PIDGains{gains.kp, gains.ki, invalid}), std::invalid_argument);
    }
}

void expectSameTerms(const PIDTerms& actual, const PIDTerms& expected)
{
    EXPECT_EQ(actual.error, expected.error);
    EXPECT_EQ(actual.proportional, expected.proportional);
    EXPECT_EQ(actual.integral, expected.integral);
    EXPECT_EQ(actual.derivative, expected.derivative);
    EXPECT_EQ(actual.output, expected.output);
}

TEST(PIDControllerTest, StartsWithZeroTerms)
{
    const PIDController controller{gains};
    expectSameTerms(controller.getTerms(), PIDTerms{0.0, 0.0, 0.0, 0.0, 0.0});
}

TEST(PIDControllerTest, StartsUninitialized)
{
    const PIDController controller{gains};
    EXPECT_FALSE(controller.isInitialized());
}

void expectRejectedUpdate(PIDController& controller, double setpoint, double measurement, double dt)
{
    SCOPED_TRACE(testing::Message() << "setpoint = " << setpoint
                                    << ", measurement = " << measurement << ", dt = " << dt);
    const PIDTerms before = controller.getTerms();
    const bool initialized = controller.isInitialized();

    EXPECT_THROW((void)controller.update(setpoint, measurement, dt), std::invalid_argument);

    expectSameTerms(controller.getTerms(), before);
    EXPECT_EQ(controller.isInitialized(), initialized);
}

TEST(PIDControllerTest, RejectsNonfiniteSetpoints)
{
    PIDController controller{gains};
    for (double setpoint : nonfinite)
    {
        expectRejectedUpdate(controller, setpoint, 1.0, 0.1);
    }
}

TEST(PIDControllerTest, RejectsNonfiniteMeasurements)
{
    PIDController controller{gains};
    for (double measurement : nonfinite)
    {
        expectRejectedUpdate(controller, 2.0, measurement, 0.1);
    }
}

TEST(PIDControllerTest, RejectsInvalidDerivativeMode)
{
    EXPECT_THROW(PIDController(PIDGains{}, static_cast<DerivativeMode>(99)), std::invalid_argument);
}

TEST(PIDControllerTest, RejectsNonpositiveOrNonfiniteTimesteps)
{
    PIDController controller{gains};
    for (double dt : {0.0, -0.1, infinity, -infinity, quietNaN})
    {
        expectRejectedUpdate(controller, 2.0, 1.0, dt);
    }
}

TEST(PIDControllerTest, AcceptsFiniteSetpointsAndMeasurementsOfEitherSignAndZero)
{
    PIDController controller{gains};
    for (double setpoint : {-2.0, 0.0, 2.0})
    {
        for (double measurement : {-1.0, 0.0, 1.0})
        {
            EXPECT_NO_THROW((void)controller.update(setpoint, measurement, 0.1));
        }
    }
}

TEST(PIDControllerTest, RejectedUpdatesPreservePreviousSample)
{
    for (auto mode : {DerivativeMode::OnError, DerivativeMode::OnMeasurement})
    {
        PIDController controller{gains, mode};
        (void)controller.update(3.0, 1.0, 0.25);
        auto reference = controller;

        expectRejectedUpdate(controller, quietNaN, -1.0, 0.25);
        expectRejectedUpdate(controller, -2.0, infinity, 0.25);
        expectRejectedUpdate(controller, -2.0, -1.0, 0.0);

        EXPECT_EQ(controller.update(2.0, 0.5, 0.25), reference.update(2.0, 0.5, 0.25));
    }
}

void expectContributions(PIDController& controller, double setpoint, double measurement, double dt,
                         PIDTerms expected)
{
    SCOPED_TRACE(testing::Message() << "setpoint = " << setpoint
                                    << ", measurement = " << measurement << ", dt = " << dt);
    const double output = controller.update(setpoint, measurement, dt);
    const PIDTerms terms = controller.getTerms();
    const double expectedOutput = expected.proportional + expected.integral + expected.derivative;

    EXPECT_DOUBLE_EQ(terms.error, setpoint - measurement);
    EXPECT_DOUBLE_EQ(terms.proportional, expected.proportional);
    EXPECT_DOUBLE_EQ(terms.integral, expected.integral);
    EXPECT_DOUBLE_EQ(terms.derivative, expected.derivative);
    EXPECT_DOUBLE_EQ(terms.output, expectedOutput);
    EXPECT_DOUBLE_EQ(output, expectedOutput);
}

TEST(PIDControllerTest, ZeroGainsKeepOutputZeroAcrossUpdates)
{
    PIDController controller{PIDGains{}};
    expectContributions(controller, 3.0, 1.0, 0.25, {});
    expectContributions(controller, -1.0, 2.0, 0.5, {});
    expectContributions(controller, 1.0, 1.0, 0.25, {});
}

TEST(PIDControllerTest, ProportionalOnlyCorrectsPositiveError)
{
    PIDController controller{PIDGains{.kp = 2.0}};
    expectContributions(controller, 4.0, 1.0, 0.25, {.proportional = 6.0});
}

TEST(PIDControllerTest, ProportionalOnlyCorrectsNegativeError)
{
    PIDController controller{PIDGains{.kp = 2.0}};
    expectContributions(controller, 1.0, 4.0, 0.25, {.proportional = -6.0});
}

TEST(PIDControllerTest, ProportionalOnlyReturnsZeroAtZeroError)
{
    PIDController controller{PIDGains{.kp = 2.0}};
    expectContributions(controller, 4.0, 1.0, 0.25, {.proportional = 6.0});
    expectContributions(controller, 4.0, 4.0, 0.25, {});
}

TEST(PIDControllerTest, IntegralOnlyAccumulatesConstantPositiveError)
{
    PIDController controller{PIDGains{.ki = 2.0}};
    expectContributions(controller, 3.0, 1.0, 0.25, {.integral = 1.0});
    expectContributions(controller, 3.0, 1.0, 0.25, {.integral = 2.0});
    expectContributions(controller, 3.0, 1.0, 0.25, {.integral = 3.0});
}

TEST(PIDControllerTest, IntegralOnlyRetainsAccumulationAtZeroError)
{
    PIDController controller{PIDGains{.ki = 2.0}};
    expectContributions(controller, 3.0, 1.0, 0.25, {.integral = 1.0});
    expectContributions(controller, 3.0, 3.0, 0.25, {.integral = 1.0});
}

TEST(PIDControllerTest, IntegralOnlyDecreasesWithNegativeError)
{
    PIDController controller{PIDGains{.ki = 2.0}};
    expectContributions(controller, 3.0, 1.0, 0.25, {.integral = 1.0});
    expectContributions(controller, 1.0, 2.0, 0.25, {.integral = 0.5});
}

TEST(PIDControllerTest, IntegralOnlyScalesWithElapsedTime)
{
    PIDController controller{PIDGains{.ki = 2.0}};
    expectContributions(controller, 3.0, 1.0, 0.125, {.integral = 0.5});
    expectContributions(controller, 3.0, 1.0, 0.5, {.integral = 2.5});
}

TEST(PIDControllerTest, IntegralAfterOneSecondIsIndependentOfUpdateFrequency)
{
    constexpr PIDGains integralOnly{.ki = 0.5};
    PIDController at100Hz{integralOnly};
    PIDController at1000Hz{integralOnly};

    for (int sample = 0; sample < 100; ++sample)
    {
        (void)at100Hz.update(3.0, 1.0, 1.0 / 100.0);
    }
    for (int sample = 0; sample < 1000; ++sample)
    {
        (void)at1000Hz.update(3.0, 1.0, 1.0 / 1000.0);
    }

    constexpr double tolerance = 1e-12;
    EXPECT_NEAR(at100Hz.getTerms().integral, 1.0, tolerance);
    EXPECT_NEAR(at1000Hz.getTerms().integral, 1.0, tolerance);
    EXPECT_NEAR(at100Hz.getTerms().integral, at1000Hz.getTerms().integral, tolerance);
}

TEST(PIDControllerTest, DerivativeOnlyIsZeroOnFirstUpdate)
{
    PIDController controller{PIDGains{.kd = 0.5}, DerivativeMode::OnError};
    expectContributions(controller, 3.0, 1.0, 0.25, {});
}

TEST(PIDControllerTest, DerivativeOnlyIsZeroForConstantError)
{
    PIDController controller{PIDGains{.kd = 0.5}, DerivativeMode::OnError};
    expectContributions(controller, 3.0, 1.0, 0.25, {});
    expectContributions(controller, 4.0, 2.0, 0.25, {});
}

TEST(PIDControllerTest, DerivativeOnlyIsNegativeForDecreasingError)
{
    PIDController controller{PIDGains{.kd = 0.5}, DerivativeMode::OnError};
    expectContributions(controller, 3.0, 1.0, 0.5, {});
    expectContributions(controller, 2.0, 1.0, 0.25, {.derivative = -2.0});
}

TEST(PIDControllerTest, DerivativeOnlyIsPositiveForIncreasingError)
{
    PIDController controller{PIDGains{.kd = 0.5}, DerivativeMode::OnError};
    expectContributions(controller, 2.0, 1.0, 0.5, {});
    expectContributions(controller, 3.0, 1.0, 0.25, {.derivative = 2.0});
}

TEST(PIDControllerTest, DerivativeOnErrorRespondsToSetpointChange)
{
    PIDController controller{PIDGains{.kd = 0.25}, DerivativeMode::OnError};
    expectContributions(controller, 1.0, 0.25, 0.125, {});
    expectContributions(controller, 2.0, 0.25, 0.125, {.derivative = 2.0});
}

TEST(PIDControllerTest, DerivativeOnMeasurementIgnoresSetpointChange)
{
    PIDController controller{PIDGains{.kd = 0.25}, DerivativeMode::OnMeasurement};
    expectContributions(controller, 1.0, 0.25, 0.125, {});
    expectContributions(controller, 2.0, 0.25, 0.125, {.derivative = 0.0});
}

TEST(PIDControllerTest, DerivativeOnErrorRespondsToMeasurementChange)
{
    PIDController controller{PIDGains{.kd = 0.25}, DerivativeMode::OnError};
    expectContributions(controller, 1.0, 0.25, 0.125, {});
    expectContributions(controller, 1.0, 0.50, 0.125, {.derivative = -0.5});
}

TEST(PIDControllerTest, DerivativeOnMeasurementRespondsToMeasurementChange)
{
    PIDController controller{PIDGains{.kd = 0.25}, DerivativeMode::OnMeasurement};
    expectContributions(controller, 1.0, 0.25, 0.125, {});
    expectContributions(controller, 1.0, 0.50, 0.125, {.derivative = -0.5});
}

TEST(PIDControllerTest, CombinesAllTermsAtConstantSetpointInBothDerivativeModes)
{
    constexpr PIDGains combinedGains{.kp = 2.0, .ki = 0.5, .kd = 0.25};
    constexpr double dt = 0.125;

    for (auto mode : {DerivativeMode::OnError, DerivativeMode::OnMeasurement})
    {
        SCOPED_TRACE(mode == DerivativeMode::OnError ? "OnError" : "OnMeasurement");
        PIDController controller{combinedGains, mode};

        const double firstOutput = controller.update(2.0, 1.0, dt);
        const PIDTerms first = controller.getTerms();
        EXPECT_DOUBLE_EQ(first.error, 1.0);
        EXPECT_DOUBLE_EQ(first.proportional, 2.0);
        EXPECT_DOUBLE_EQ(first.integral, 0.0625);
        EXPECT_DOUBLE_EQ(first.derivative, 0.0);
        EXPECT_DOUBLE_EQ(first.output, 2.0625);
        EXPECT_DOUBLE_EQ(firstOutput, 2.0625);

        const double secondOutput = controller.update(2.0, 1.25, dt);
        const PIDTerms second = controller.getTerms();
        EXPECT_DOUBLE_EQ(second.error, 0.75);
        EXPECT_DOUBLE_EQ(second.proportional, 1.5);
        EXPECT_DOUBLE_EQ(second.integral, 0.109375);
        EXPECT_DOUBLE_EQ(second.derivative, -0.5);
        EXPECT_DOUBLE_EQ(second.output, 1.109375);
        EXPECT_DOUBLE_EQ(secondOutput, 1.109375);
    }
}

TEST(PIDControllerTest, ResetClearsAllTermsAndInitializationFlag)
{
    PIDController controller{gains};
    (void)controller.update(3.0, 1.0, 0.25);
    (void)controller.update(3.0, 1.5, 0.25);
    const PIDTerms before = controller.getTerms();
    ASSERT_TRUE(controller.isInitialized());
    ASSERT_NE(before.proportional, 0.0);
    ASSERT_NE(before.integral, 0.0);
    ASSERT_NE(before.derivative, 0.0);

    controller.reset();

    expectSameTerms(controller.getTerms(), PIDTerms{0.0, 0.0, 0.0, 0.0, 0.0});
    EXPECT_FALSE(controller.isInitialized());
}

TEST(PIDControllerTest, ResetPreservesGainsAndDerivativeMode)
{
    for (auto mode : {DerivativeMode::OnError, DerivativeMode::OnMeasurement})
    {
        PIDController controller{gains, mode};
        (void)controller.update(3.0, 1.0, 0.25);

        controller.reset();

        const PIDGains stored = controller.getGains();
        EXPECT_EQ(stored.kp, gains.kp);
        EXPECT_EQ(stored.ki, gains.ki);
        EXPECT_EQ(stored.kd, gains.kd);
        EXPECT_EQ(controller.getDerivativeMode(), mode);
    }
}

TEST(PIDControllerTest, FirstUpdateAfterResetHasZeroDerivative)
{
    for (auto mode : {DerivativeMode::OnError, DerivativeMode::OnMeasurement})
    {
        SCOPED_TRACE(mode == DerivativeMode::OnError ? "OnError" : "OnMeasurement");
        PIDController controller{PIDGains{.kd = 0.25}, mode};
        (void)controller.update(2.0, 0.25, 0.125);
        (void)controller.update(2.0, 0.50, 0.125);
        ASSERT_NE(controller.getTerms().derivative, 0.0);

        controller.reset();

        expectContributions(controller, 2.0, 1.0, 0.125, {.derivative = 0.0});
    }
}

TEST(PIDControllerTest, ControllerInstancesKeepIndependentStateAndHistory)
{
    for (auto mode : {DerivativeMode::OnError, DerivativeMode::OnMeasurement})
    {
        SCOPED_TRACE(mode == DerivativeMode::OnError ? "OnError" : "OnMeasurement");
        PIDController first{gains, mode};
        PIDController second{gains, mode};

        (void)first.update(3.0, 1.0, 0.25);
        const PIDTerms firstSample = first.getTerms();
        EXPECT_FALSE(second.isInitialized());
        expectSameTerms(second.getTerms(), PIDTerms{});

        (void)second.update(-1.0, 2.0, 0.25);
        EXPECT_DOUBLE_EQ(second.getTerms().derivative, 0.0);
        expectSameTerms(first.getTerms(), firstSample);

        second.reset();
        EXPECT_TRUE(first.isInitialized());
        expectSameTerms(first.getTerms(), firstSample);
        (void)first.update(3.0, 1.5, 0.25);
        EXPECT_DOUBLE_EQ(first.getTerms().derivative, -0.25);
        EXPECT_FALSE(second.isInitialized());
        expectSameTerms(second.getTerms(), PIDTerms{});
    }
}

} // namespace
