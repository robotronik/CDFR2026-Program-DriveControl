#include <math.h>
#include "Wheel.h"
#include "config.h"
#include "types/structs.h"

Wheel* wheelA = nullptr; // WheelA at 0°
Wheel* wheelB = nullptr; // WheelB at 120°
Wheel* wheelC = nullptr; // WheelC at 240°

Wheel::Wheel(double dist, double ang, double diameter, Motor* motorPtr) :
    distanceToCenter(dist), angle(ang), diam(diameter), motor(motorPtr) 
{
    // Constructor implementation
}


// Updates the speed of a single wheel given the commanded linear and angular velocities.
// linear: linear speed of robot in mm/s
// theta: current error angle to target in degrees (robot-relative)
// angular: angular speed of robot in degrees/s
void Wheel::update(double linear, double theta, double angular) {
    double rad = (angle + theta) * DEG_TO_RAD;

    double circumference = PI * diam; // in mm
    double robotCircumference = 2 * PI * distanceToCenter; // in mm
    
    // Compute the wheel speed by projecting the command linear velocity and adding the contribution of rotational velocity.
    // The wheel speed is in mm/s.
    double wheelSpeed = linear * -sin(rad) + robotCircumference * angular / 360;

    // Convert the wheel speed to revolutions per second (rps).
    double wheelSpeedRPS = wheelSpeed / circumference; // in rps
    // Set the speed of the motor.
    setSpeed(wheelSpeedRPS); // Set the speed of the motor
}

// Commands the wheel from a global velocity (mm/s), a global heading and an
// angular velocity (deg/s).
void Wheel::setGlobalVelocity(double vx, double vy, double angular, double heading) {
    double rad = (angle + heading) * DEG_TO_RAD;
    double wheelSpeed = vx * -sin(rad) + vy * cos(rad) + distanceToCenter * angular * DEG_TO_RAD; // mm/s
    double circumference = PI * diam; // in mm
    setSpeed(wheelSpeed / circumference); // to rps
}

// speed is in rps
void Wheel::setSpeed(double speed) {
    double maxSpeed = 6.8; // in rps  (400 rpm motors)
    int speedPercent = 100 * speed / maxSpeed;
    motor->SetSpeedSigned(speedPercent); // Set the speed of the motor
}

// Returns the wheel speed in mm/s
double Wheel::getSpeed() {
    double circumference = PI * diam; // in mm
    double speedRPS = motor->GetSpeed(); // in rps
    return speedRPS * circumference; // in mm/s
}

// Return the slip of the wheel in mm/s, 
// Positive slip means the wheel is moving faster than the robot,
// Negative slip means the robot is moving faster than the wheel speed
bool Wheel::isSlipping(double theta, double robotVelX, double robotVelY, double robotAngularVel) {
    // Calculate the expected wheel speed based on robot velocity and wheel geometry
    double rad = (angle + theta) * DEG_TO_RAD;
    double expectedWheelSpeed = robotVelX * -sin(rad) + robotVelY * cos(rad) + distanceToCenter * robotAngularVel * DEG_TO_RAD;
    double wheelSpeed = getSpeed();
    if (abs(wheelSpeed) < 20) { // very low speed, consider no slip to avoid noise
        return false;
    }
    if (abs(wheelSpeed - expectedWheelSpeed) > 50) { // slip threshold in mm/s
        return true;
    }
    return false;
}