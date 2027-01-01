/**
 * @file PIDController.cpp
 * @author Vincent Li (li.vincent0@gmail.com)
 *
 */

#include "PIDController.hpp"

#include <cmath>
#include <stdexcept>

static bool isValidGain(double gain);

PIDController::PIDController(PIDGains gains, DerivativeMode derivativeMode)
{
    if (!(isValidGain(gains.kp) && isValidGain(gains.ki) && isValidGain(gains.kd)))
    {
        throw std::invalid_argument("Valid gain values required.");
    }
    else if ((derivativeMode != DerivativeMode::OnError) &&
             (derivativeMode != DerivativeMode::OnMeasurement))
    {
        throw std::invalid_argument("Invalid derivative mode.");
    }
    else
    {
        this->gains_.kp = gains.kp;
        this->gains_.ki = gains.ki;
        this->gains_.kd = gains.kd;
        this->derivativeMode_ = derivativeMode;
        this->initialized_ = false;
    }
}

double PIDController::update(double setpoint, double measurement, double dt)
{
    if (!std::isfinite(setpoint) || !std::isfinite(measurement))
    {
        throw std::invalid_argument("Setpoint and measurement must be finite.");
    }
    else if (!std::isfinite(dt) || dt <= 0.0)
    {
        throw std::invalid_argument("Timestep must be positive and finite.");
    }
    else
    {

        // Calculate error
        this->terms_.error = setpoint - measurement;

        // Calculate P
        this->terms_.proportional = this->gains_.kp * this->terms_.error;

        // Accumulate I
        this->terms_.integral += this->gains_.ki * this->terms_.error * dt;

        // Previous sample available?  Calculate D.
        // Otherwise, D = 0.

        if (this->initialized_)
        {
            switch (this->derivativeMode_)
            {
            case DerivativeMode::OnError:
                this->terms_.derivative =
                    this->gains_.kd * (this->terms_.error - this->previousError_) / dt;
                break;
            case DerivativeMode::OnMeasurement:
                this->terms_.derivative =
                    (-1) * this->gains_.kd * (measurement - this->previousMeasurement_) / dt;
                break;
            }
        }
        else
        {
            this->terms_.derivative = 0;
        }

        this->terms_.output =
            this->terms_.proportional + this->terms_.integral + this->terms_.derivative;

        // Update previous error and measurement
        this->previousError_ = this->terms_.error;
        this->previousMeasurement_ = measurement;
        this->initialized_ = true;
    }

    return this->terms_.output;
}

void PIDController::reset() noexcept
{
    this->terms_.error = 0;
    this->terms_.proportional = 0;
    this->terms_.integral = 0;
    this->terms_.derivative = 0;
    this->terms_.output = 0;
    this->previousError_ = 0;
    this->previousMeasurement_ = 0;
    this->initialized_ = false;
}

PIDGains PIDController::getGains() const noexcept
{
    return this->gains_;
}

PIDTerms PIDController::getTerms() const noexcept
{
    return this->terms_;
}

bool PIDController::isInitialized() const noexcept
{
    return this->initialized_;
}

DerivativeMode PIDController::getDerivativeMode() const noexcept
{
    return this->derivativeMode_;
}

static inline bool isValidGain(double gain)
{
    return std::isfinite(gain) && (gain >= 0);
}
