//VERSION 6.3 - Refactored
/*  AR4 Robot Control Software - Configuration Header
    Copyright (c) 2024, Chris Annin
    All rights reserved.
    
    Redistribution and use in source and binary forms, with or without
    modification, are permitted under the original license terms.
*/

#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

//=============================================================================
// PIN DEFINITIONS
//=============================================================================

// Step pins
const int J1stepPin = 0;
const int J2stepPin = 2;
const int J3stepPin = 4;
const int J4stepPin = 6;
const int J5stepPin = 8;
const int J6stepPin = 10;
const int J7stepPin = 12;
const int J8stepPin = 32;
const int J9stepPin = 40;

// Direction pins
const int J1dirPin = 1;
const int J2dirPin = 3;
const int J3dirPin = 5;
const int J4dirPin = 7;
const int J5dirPin = 9;
const int J6dirPin = 11;
const int J7dirPin = 13;
const int J8dirPin = 33;
const int J9dirPin = 41;

// Calibration pins
const int J1calPin = 26;
const int J2calPin = 27;
const int J3calPin = 28;
const int J4calPin = 29;
const int J5calPin = 30;
const int J6calPin = 31;
const int J7calPin = 36;
const int J8calPin = 37;
const int J9calPin = 38;

// Emergency stop pin
const int EstopPin = 39;

//=============================================================================
// ROBOT CONSTANTS
//=============================================================================

#define ROBOT_nDOFs 6
const int NUM_JOINTS = 9;

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

//=============================================================================
// DENAVIT-HARTENBERG PARAMETERS
//=============================================================================
// Format: {theta, alpha, d, a}

extern float DHparams[6][4];

//=============================================================================
// AXIS LIMITS (degrees)
//=============================================================================

extern float J1axisLimPos, J1axisLimNeg;
extern float J2axisLimPos, J2axisLimNeg;
extern float J3axisLimPos, J3axisLimNeg;
extern float J4axisLimPos, J4axisLimNeg;
extern float J5axisLimPos, J5axisLimNeg;
extern float J6axisLimPos, J6axisLimNeg;
extern float J7axisLimPos, J7axisLimNeg;
extern float J8axisLimPos, J8axisLimNeg;
extern float J9axisLimPos, J9axisLimNeg;

// Total axis travel
extern float J1axisLim, J2axisLim, J3axisLim;
extern float J4axisLim, J5axisLim, J6axisLim;
extern float J7axisLim, J8axisLim, J9axisLim;

//=============================================================================
// MOTOR CONFIGURATION
//=============================================================================

// Motor steps per degree
extern float J1StepDeg, J2StepDeg, J3StepDeg;
extern float J4StepDeg, J5StepDeg, J6StepDeg;
extern float J7StepDeg, J8StepDeg, J9StepDeg;

// Motor direction settings (0 or 1)
extern int J1MotDir, J2MotDir, J3MotDir;
extern int J4MotDir, J5MotDir, J6MotDir;
extern int J7MotDir, J8MotDir, J9MotDir;

// Calibration direction settings
extern int J1CalDir, J2CalDir, J3CalDir;
extern int J4CalDir, J5CalDir, J6CalDir;
extern int J7CalDir, J8CalDir, J9CalDir;

// Step limits
extern int J1StepLim, J2StepLim, J3StepLim;
extern int J4StepLim, J5StepLim, J6StepLim;
extern int J7StepLim, J8StepLim, J9StepLim;

// Zero step positions
extern int J1zeroStep, J2zeroStep, J3zeroStep;
extern int J4zeroStep, J5zeroStep, J6zeroStep;
extern int J7zeroStep, J8zeroStep, J9zeroStep;

//=============================================================================
// ENCODER CONFIGURATION
//=============================================================================

extern float J1encMult, J2encMult, J3encMult;
extern float J4encMult, J5encMult, J6encMult;
extern int encOffset;

//=============================================================================
// CALIBRATION OFFSETS
//=============================================================================

extern float J1calBaseOff, J2calBaseOff, J3calBaseOff;
extern float J4calBaseOff, J5calBaseOff, J6calBaseOff;
extern float J7calBaseOff, J8calBaseOff, J9calBaseOff;

//=============================================================================
// SPEED CONSTANTS
//=============================================================================

extern float minSpeedDelay;
extern float maxMMperSec;
extern float linWayDistSP;
extern float JogStepInc;

//=============================================================================
// HELPER ARRAYS - Provide arrays for batch operations
//=============================================================================

inline void getStepPins(int pins[9]) {
  pins[0] = J1stepPin; pins[1] = J2stepPin; pins[2] = J3stepPin;
  pins[3] = J4stepPin; pins[4] = J5stepPin; pins[5] = J6stepPin;
  pins[6] = J7stepPin; pins[7] = J8stepPin; pins[8] = J9stepPin;
}

inline void getDirPins(int pins[9]) {
  pins[0] = J1dirPin; pins[1] = J2dirPin; pins[2] = J3dirPin;
  pins[3] = J4dirPin; pins[4] = J5dirPin; pins[5] = J6dirPin;
  pins[6] = J7dirPin; pins[7] = J8dirPin; pins[8] = J9dirPin;
}

inline void getCalPins(int pins[9]) {
  pins[0] = J1calPin; pins[1] = J2calPin; pins[2] = J3calPin;
  pins[3] = J4calPin; pins[4] = J5calPin; pins[5] = J6calPin;
  pins[6] = J7calPin; pins[7] = J8calPin; pins[8] = J9calPin;
}

#endif // CONFIG_H
