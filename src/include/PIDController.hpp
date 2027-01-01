/**
 * @file PIDController.hpp
 * @author Vincent Li (li.vincent0@gmail.com)
 * @brief Basic PID controller.
 *
 */

#pragma once

enum class DerivativeMode
{
    OnError,
    OnMeasurement
};

struct PIDGains
{
    double kp{0.0};
    double ki{0.0};
    double kd{0.0};
};

struct PIDTerms
{
    double error{0.0};
    double proportional{0.0};
    double integral{0.0};
    double derivative{0.0};
    double output{0.0};
};

class PIDController
{
  public:
    explicit PIDController(PIDGains gains,
                           DerivativeMode derivativeMode = DerivativeMode::OnMeasurement);

    [[nodiscard]] double update(double setpoint, double measurement, double dt);

    void reset() noexcept;

    [[nodiscard]] PIDGains getGains() const noexcept;

    [[nodiscard]] PIDTerms getTerms() const noexcept;

    [[nodiscard]] bool isInitialized() const noexcept;

    [[nodiscard]] DerivativeMode getDerivativeMode() const noexcept;

  private:
    PIDGains gains_;
    DerivativeMode derivativeMode_;

    PIDTerms terms_{};

    double previousError_{0.0};
    double previousMeasurement_{0.0};

    bool initialized_{false};
};
