/*  AR4 Robot Control Software - Command Processor Header
    Copyright (c) 2024, Chris Annin
    All rights reserved.
*/

#ifndef COMMAND_PROCESSOR_H
#define COMMAND_PROCESSOR_H

#include "Config.h"
#include "RobotState.h"
#include "Kinematics.h"
#include "MotorControl.h"
#include "Communication.h"
#include "SDCard.h"

//=============================================================================
// FUNCTION DECLARATIONS
//=============================================================================

/// Execute Move J command
void moveJ(String inData, bool response, bool precalc, bool simspeed);

/// Handle calibration command (LL)
void handleCalibration(String inData);

/// Handle joint jog command (LJ)
void handleJointJog(String inData);

/// Handle cartesian jog command (LC)
void handleCartesianJog(String inData);

/// Handle tool jog command (JT)
void handleToolJog(String inData);

/// Handle linear move command (ML)
void handleLinearMove(String inData);

/// Handle circular move command (MC)
void handleCircularMove(String inData);

/// Handle arc move command (MA)
void handleArcMove(String inData);

/// Handle spline move command (MS)
void handleSplineMove(String inData);

/// Handle SD card operations
void handleSDCard(String inData);

/// Handle parameter update command (UP)
void handleParameterUpdate(String inData);

/// Handle external axis calibration (CE)
void handleExternalAxisCalibration(String inData);

#endif // COMMAND_PROCESSOR_H
