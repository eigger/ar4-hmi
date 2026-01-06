/*  AR4 Robot Control Software - Communication Header
    Copyright (c) 2024, Chris Annin
    All rights reserved.
*/

#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include <Arduino.h>
#include <ModbusMaster.h>

//=============================================================================
// GLOBALS
//=============================================================================

extern String cmdBuffer1;
extern String cmdBuffer2;
extern String cmdBuffer3;
extern String inData;
extern String recData;
extern String moveSequence;
extern ModbusMaster node;

//=============================================================================
// FUNCTION DECLARATIONS
//=============================================================================

/// Initialize communication peripherals
void initCommunication();

/// Process incoming serial data
void processSerial();

/// Shift command buffer array
void shiftCMDarray();

/// Send Modbus query
int32_t modbusQuerry(String inData, int function);

/// Emergency stop handler
void EstopProg();

#endif // COMMUNICATION_H
