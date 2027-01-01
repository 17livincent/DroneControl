/**
 * @file RotationalDynamics.hpp
 * @author Vincent Li (li.vincent0@gmail.com)
 * @brief Handle calculations for rotational dynamics such as torque,
 * angle, angular velocity, and angular acceleration.
 *
 */

#pragma once

class RotationalDynamics
{
  public:
    /**
     * @brief Construct a new Rotational Dynamics object
     *
     * @param momentOfInertia kg * m^2
     */
    explicit RotationalDynamics(double momentOfInertia);

    /**
     * @brief Update given a new torque and measurement time.
     *
     * @param torque N*m
     * @param dt seconds
     */
    void update(double torque, double dt);

    /**
     * @brief Reset tracked angular position, velocity, and acceleration.
     *
     */
    void reset();

    [[nodiscard]] double getAngle() const;
    [[nodiscard]] double getAngularVelocity() const;
    [[nodiscard]] double getAngularAcceleration() const;
    [[nodiscard]] double getMomentOfInertia() const;

  private:
    // Moment of inertia in kg * m^2
    double momentOfInertia_;

    // Angular position in radians
    double angle_{0.0};
    // Angular velocity in rad/s
    double angularVelocity_{0.0};
    // Angular acceleration in rad/s^2
    double angularAcceleration_{0.0};
};
