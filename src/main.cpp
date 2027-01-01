#include "RotationalDynamics.hpp"

#include <cstddef>
#include <iostream>

void testRotationalDynamics();

int main()
{
    std::cout << "DroneControl Simulator" << std::endl;

    testRotationalDynamics();

    return 0;
}

void testRotationalDynamics()
{
    const double APPLIED_TORQUE = 0.01;
    const double TIMESTEP = 0.01;
    RotationalDynamics rotationalDynamics = RotationalDynamics{0.002};

    std::cout << "Test rotational dynamics..." << std::endl;

    for (std::size_t iteration = 0; iteration < 100; iteration++)
    {
        std::cout << iteration * TIMESTEP << "s:" << "Angle: " << rotationalDynamics.getAngle()
                  << "\tAngular Velocity: " << rotationalDynamics.getAngularVelocity()
                  << "\tAngular Acceleration: " << rotationalDynamics.getAngularAcceleration()
                  << std::endl;
        rotationalDynamics.update(APPLIED_TORQUE, TIMESTEP);
    }
}
