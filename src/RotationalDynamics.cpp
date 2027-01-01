/**
 * @file RotationalDynamics.hpp
 * @author Vincent Li (li.vincent0@gmail.com)
 *
 */

#include "RotationalDynamics.hpp"

#include <cmath>
#include <stdexcept>

static inline bool isValidMomentOfInertia(double momentOfInertia);
static inline bool isValidDt(double dt);
static inline bool isValidTorque(double torque);

RotationalDynamics::RotationalDynamics(double momentOfInertia) {
    if(isValidMomentOfInertia(momentOfInertia)){
        this->momentOfInertia_ = momentOfInertia;
    }
    else
    {
        throw std::invalid_argument("Valid moment of inertia required.");
    }
}

void RotationalDynamics::update(double torque, double dt) {
    if(isValidTorque(torque) && isValidDt(dt))
    {
        // Calculate acceleration
        this->angularAcceleration_ = torque / this->momentOfInertia_;

        // Update velocity
        this->angularVelocity_ = this->angularVelocity_ + this->angularAcceleration_ * dt;

        // Update angle
        this->angle_ = this->angle_ + this->angularVelocity_ * dt;
    }
    else
    {
        throw std::invalid_argument("Valid torque and dt values required.");
    }
}

void RotationalDynamics::reset() {
    this->angle_ = 0;
    this->angularVelocity_ = 0;
    this->angularAcceleration_ = 0;
}

double RotationalDynamics::getAngle() const {
    return this->angle_;
}

double RotationalDynamics::getAngularVelocity() const {
    return this->angularVelocity_;
}

double RotationalDynamics::getAngularAcceleration() const {
    return this->angularAcceleration_;
}

double RotationalDynamics::getMomentOfInertia() const {
    return this->momentOfInertia_;
}

static inline bool isValidMomentOfInertia(double momentOfInertia)
{
    return (momentOfInertia > 0) && std::isfinite(momentOfInertia);
}

static inline bool isValidDt(double dt)
{
    return (dt > 0) && std::isfinite(dt);
}

static inline bool isValidTorque(double torque)
{
    return std::isfinite(torque);
}
