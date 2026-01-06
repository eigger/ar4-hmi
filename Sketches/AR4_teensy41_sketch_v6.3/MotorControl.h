/*  AR4 Robot Control Software - Motor Control Header
    Copyright (c) 2024, Chris Annin
    All rights reserved.
*/

#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "Config.h"
#include "RobotState.h"

//=============================================================================
// FUNCTION DECLARATIONS
//=============================================================================

/// Drive motors with joint interpolation (trapezoidal speed profile)
void driveMotorsJ(int J1step, int J2step, int J3step, int J4step, int J5step, int J6step,
                  int J7step, int J8step, int J9step,
                  int J1dir, int J2dir, int J3dir, int J4dir, int J5dir, int J6dir,
                  int J7dir, int J8dir, int J9dir,
                  String SpeedType, float SpeedVal, float ACCspd, float DCCspd, float ACCramp);

/// Drive motors for G-code moves (simpler speed profile)
void driveMotorsG(int J1step, int J2step, int J3step, int J4step, int J5step, int J6step,
                  int J7step, int J8step, int J9step,
                  int J1dir, int J2dir, int J3dir, int J4dir, int J5dir, int J6dir,
                  int J7dir, int J8dir, int J9dir,
                  String SpeedType, float SpeedVal, float ACCspd, float DCCspd, float ACCramp);

/// Drive motors for linear move (with lookahead/spline support)
void driveMotorsL(int J1step, int J2step, int J3step, int J4step, int J5step, int J6step,
                  int J7step, int J8step, int J9step,
                  int J1dir, int J2dir, int J3dir, int J4dir, int J5dir, int J6dir,
                  int J7dir, int J8dir, int J9dir,
                  float curDelay);

/// Drive motors to limit switches for calibration
void driveLimit(const int steps[], float SpeedVal);

/// Initialize motor pins
void initMotorPins();

#endif // MOTOR_CONTROL_H
