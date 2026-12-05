#pragma once

#include "interface/drive_interface.h"

// Readonly (debug)
extern double errDistance;
extern double errHeading;

// Drive v2: latest velocity target sent by the Raspberry Pi.
// Called from the I2C receive interrupt.
void setVelocityTarget(target_t target);

void updateWheels();
void calculateSlip();

// True while the wheels are slipping (e.g. pushing against a wall).
bool isSlipDetected();
