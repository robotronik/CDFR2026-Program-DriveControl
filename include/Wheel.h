#pragma once
#include "Motor.h"

// A simple class that represents an individual wheel.
class Wheel {
public:
    // Constructor to initialize wheel geometry.
    Wheel(double dist, double ang, double diameter, Motor* motorPtr);
    ~Wheel(){};

    void update(double linear, double theta, double angular);
    // Command the wheel from a global velocity and a global heading.
    // vx, vy in mm/s (global), angular in deg/s, heading in deg.
    void setGlobalVelocity(double vx, double vy, double angular, double heading);
    void setSpeed(double speed);
    double getSpeed();
    bool isSlipping(double theta, double robotVelX, double robotVelY, double robotAngularVel);

private:
    // The distance from the center of the robot to the wheel (in mm)
    double distanceToCenter;
    // The mounting angle of the wheel relative to the robot's frame (in degrees)
    double angle;
    // The wheel's diameter (in mm)
    double diam;

    Motor* motor;
};

extern Wheel* wheelA;
extern Wheel* wheelB;
extern Wheel* wheelC;