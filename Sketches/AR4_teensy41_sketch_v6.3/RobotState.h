/*  AR4 Robot Control Software - Robot State Header
    Copyright (c) 2024, Chris Annin
    All rights reserved.
*/

#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

#include "Config.h"
#include <Encoder.h>

//=============================================================================
// POSITION STATE VARIABLES
//=============================================================================

// Current step positions for all joints
extern int J1StepM, J2StepM, J3StepM;
extern int J4StepM, J5StepM, J6StepM;
extern int J7StepM, J8StepM, J9StepM;

// Joint angles (input and output)
extern float JangleIn[ROBOT_nDOFs];
extern float JangleOut[ROBOT_nDOFs];
extern float joints_estimate[ROBOT_nDOFs];
extern float SolutionMatrix[ROBOT_nDOFs][4];

// Cartesian positions (input and output)
extern float xyzuvw_In[ROBOT_nDOFs];
extern float xyzuvw_Out[ROBOT_nDOFs];
extern float xyzuvw_Temp[ROBOT_nDOFs];

// External axis positions
extern float J7_pos, J8_pos, J9_pos;
extern float J7_In, J8_In, J9_In;

//=============================================================================
// LOOP MODE AND COLLISION STATE
//=============================================================================

extern int J1LoopMode, J2LoopMode, J3LoopMode;
extern int J4LoopMode, J5LoopMode, J6LoopMode;

extern int J1collisionTrue, J2collisionTrue, J3collisionTrue;
extern int J4collisionTrue, J5collisionTrue, J6collisionTrue;
extern int TotalCollision;
extern int KinematicError;

//=============================================================================
// STATUS FLAGS
//=============================================================================

extern String Alarm;
extern String speedViolation;
extern String debug;
extern String flag;
extern String WristCon;
extern bool estopActive;

//=============================================================================
// ENCODER STATE
//=============================================================================

extern int J1EncSteps, J2EncSteps, J3EncSteps;
extern int J4EncSteps, J5EncSteps, J6EncSteps;

extern Encoder J1encPos;
extern Encoder J2encPos;
extern Encoder J3encPos;
extern Encoder J4encPos;
extern Encoder J5encPos;
extern Encoder J6encPos;

//=============================================================================
// ROUNDING STATE
//=============================================================================

extern float rndArcStart[6];
extern float rndArcMid[6];
extern float rndArcEnd[6];
extern float rndCalcCen[6];
extern String rndData;
extern bool rndTrue;
extern float rndSpeed;
extern bool splineTrue;
extern bool splineEndReceived;

//=============================================================================
// FUNCTION DECLARATIONS
//=============================================================================

/// Initialize robot state variables
void initRobotState();

/// Update position from step counts
void updatePos();

/// Send current robot position over serial
void sendRobotPos();

/// Send robot position during spline moves
void sendRobotPosSpline();

/// Correct position using encoder readings
void correctRobotPos();

/// Reset all encoders to current position
void resetEncoders();

/// Check encoders for collision detection
void checkEncoders();

/// Get step monitor values as array
void getStepMonitors(int stepM[9]);

/// Set step monitor values from array
void setStepMonitors(const int stepM[9]);

#endif // ROBOT_STATE_H
