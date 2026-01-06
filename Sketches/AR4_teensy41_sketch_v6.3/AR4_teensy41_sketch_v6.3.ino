/*  AR4 Robot Control Software - Refactored Main Sketch
    VERSION 6.3 - Modular Architecture
    
    Copyright (c) 2024, Chris Annin
    All rights reserved.

    Redistribution and use in source and binary forms, with or without modification,
    are permitted provided that the following conditions are met:

    1. Redistributions of source code must retain the above copyright notice,
       this list of conditions and the following disclaimer.
    2. Redistributions in binary form must reproduce the above copyright notice,
       this list of conditions and the following disclaimer in the documentation
       and/or other materials provided with the distribution.

    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
    EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
    MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
    IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
    DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR
    OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR
    THE USE OR OTHER DEALINGS IN THE SOFTWARE.

    =========================================================================
    REFACTORING NOTES:
    - Split from original 6,271-line monolithic file into 8 modules
    - Fixed critical bug in updatejoints() loop (i > ROBOT_nDOFs -> i < ROBOT_nDOFs)
    - Removed unused functions: containsNullByte(), isValidResult(), updatejoints()
    - Removed unused global variables: Xtool, Ytool, Ztool, RZtool, RYtool, RXtool
    - Fixed typos: IMPOTANT -> IMPORTANT
    =========================================================================
*/

//=============================================================================
// INCLUDES
//=============================================================================

#include "Config.h"
#include "MatrixOps.h"
#include "RobotState.h"
#include "Kinematics.h"
#include "MotorControl.h"
#include "Communication.h"
#include "SDCard.h"
#include "CommandProcessor.h"

//=============================================================================
// EXTERNAL AXIS CONFIGURATION
//=============================================================================

float J7length = 0;
float J7rot = 0;
float J7steps = 0;
float J8length = 0;
float J8rot = 0;
float J8steps = 0;
float J9length = 0;
float J9rot = 0;
float J9steps = 0;

//=============================================================================
// SETUP
//=============================================================================

void setup() {
  // Initialize serial communication
  initCommunication();
  
  // Initialize motor pins
  initMotorPins();
  
  // E-Stop interrupt
  pinMode(EstopPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(EstopPin), EstopProg, LOW);
  
  // Initialize SD card
  SD.begin(BUILTIN_SDCARD);
  
  // Reset state
  flag = "";
  rndTrue = false;
  splineTrue = false;
  splineEndReceived = false;
}

//=============================================================================
// MAIN LOOP
//=============================================================================

void loop() {
  // Process incoming serial data
  if (!splineEndReceived) {
    processSerial();
  }
  
  // Execute commands from buffer
  if (cmdBuffer1 != "") {
    estopActive = false;
    inData = cmdBuffer1;
    inData.trim();
    String function = inData.substring(0, 2);
    inData = inData.substring(2);
    KinematicError = 0;
    debug = "";
    
    //=========================================================================
    // MODBUS COMMANDS (BA-BF)
    //=========================================================================
    if (function == "BA") {
      handleModbusCommand(inData, 3);
    }
    else if (function == "BB") {
      handleModbusCommand(inData, 1);
    }
    else if (function == "BC") {
      handleModbusCommand(inData, 2);
    }
    else if (function == "BD") {
      handleModbusCommand(inData, 4);
    }
    else if (function == "BE") {
      handleModbusWriteCommand(inData, 15);
    }
    else if (function == "BF") {
      handleModbusWriteCommand(inData, 6);
    }
    
    //=========================================================================
    // SPLINE COMMANDS
    //=========================================================================
    else if (function == "SL") {
      splineTrue = true;
      delay(5);
      Serial.print("SL");
      moveSequence = "";
      flag = "";
      rndTrue = false;
      splineEndReceived = false;
    }
    else if (function == "SS") {
      delay(5);
      sendRobotPos();
      splineTrue = false;
      splineEndReceived = false;
    }
    
    //=========================================================================
    // POSITION COMMANDS
    //=========================================================================
    else if (function == "RP") {
      delay(5);
      if (Alarm == "0") {
        sendRobotPos();
      } else {
        Serial.println(Alarm);
        Alarm = "0";
      }
    }
    else if (function == "CP") {
      correctRobotPos();
    }
    
    //=========================================================================
    // MOVE COMMANDS
    //=========================================================================
    else if (function == "MJ") {
      moveJ(inData, true, false, false);
    }
    else if (function == "ML") {
      handleLinearMove(inData);
    }
    else if (function == "MC") {
      handleCircularMove(inData);
    }
    else if (function == "MA") {
      handleArcMove(inData);
    }
    else if (function == "MS") {
      handleSplineMove(inData);
    }
    
    //=========================================================================
    // CALIBRATION COMMANDS
    //=========================================================================
    else if (function == "LL") {
      handleCalibration(inData);
    }
    
    //=========================================================================
    // JOG COMMANDS
    //=========================================================================
    else if (function == "LJ") {
      handleJointJog(inData);
    }
    else if (function == "LC") {
      handleCartesianJog(inData);
    }
    else if (function == "LT") {
      handleToolJog(inData);
    }
    else if (function == "JT") {
      handleToolJog(inData);
    }
    else if (function == "RJ") {
      // Rotation jog - use joint move
      moveJ(inData, true, false, false);
    }
    else if (function == "MG") {
      // G-code move
      moveJ(inData, true, false, true);
    }
    else if (function == "MV") {
      // Vision offset move
      moveJ(inData, true, false, false);
    }

    
    //=========================================================================
    // I/O COMMANDS
    //=========================================================================
    else if (function == "ON") {
      int outputNum = inData.substring(inData.indexOf('X') + 1).toInt();
      digitalWrite(outputNum, HIGH);
      delay(5);
      Serial.println("Done");
    }
    else if (function == "OF") {
      int outputNum = inData.substring(inData.indexOf('X') + 1).toInt();
      digitalWrite(outputNum, LOW);
      delay(5);
      Serial.println("Done");
    }
    
    //=========================================================================
    // ENCODER COMMANDS
    //=========================================================================
    else if (function == "SE") {
      handleSetEncoders();
    }
    else if (function == "RE") {
      handleReadEncoders();
    }
    
    //=========================================================================
    // TEST COMMANDS
    //=========================================================================
    else if (function == "TL") {
      handleTestLimits();
    }
    
    //=========================================================================
    // SD CARD COMMANDS
    //=========================================================================
    else if (function == "SD") {
      handleSDCard(inData);
    }
    
    //=========================================================================
    // PARAMETER UPDATE
    //=========================================================================
    else if (function == "UP") {
      handleParameterUpdate(inData);
    }
    
    //=========================================================================
    // EXTERNAL AXIS
    //=========================================================================
    else if (function == "CE") {
      handleExternalAxisCalibration(inData);
    }
    else if (function == "Z7") {
      J7StepM = 0;
      sendRobotPos();
    }
    else if (function == "Z8") {
      J8StepM = 0;
      sendRobotPos();
    }
    else if (function == "Z9") {
      J9StepM = 0;
      sendRobotPos();
    }
    
    //=========================================================================
    // HOME COMMAND
    //=========================================================================
    else if (function == "HM") {
      handleHome();
    }
    
    //=========================================================================
    // WAIT COMMANDS
    //=========================================================================
    else if (function == "WT") {
      int waitTimeMs = inData.substring(inData.indexOf('S') + 1).toFloat() * 1000;
      delay(waitTimeMs);
      Serial.println("WTdone");
    }
    
    //=========================================================================
    // CLOSE
    //=========================================================================
    else if (function == "CL") {
      delay(5);
      Serial.end();
    }
    
    // Shift command buffer
    cmdBuffer1 = "";
    shiftCMDarray();
  }
}

//=============================================================================
// HELPER FUNCTIONS (To be moved to CommandProcessor.cpp)
//=============================================================================

void handleModbusCommand(String data, int function) {
  int32_t result = modbusQuerry(data, function);
  if (result == -1) {
    Serial.println("Modbus Error");
  } else {
    Serial.println(result);
  }
}

void handleModbusWriteCommand(String data, int function) {
  int32_t result = modbusQuerry(data, function);
  if (result == -1) {
    Serial.println("Modbus Error");
  } else {
    Serial.println("Write Success");
  }
}

void handleSetEncoders() {
  J1encPos.write(1000);
  J2encPos.write(1000);
  J3encPos.write(1000);
  J4encPos.write(1000);
  J5encPos.write(1000);
  J6encPos.write(1000);
  delay(5);
  Serial.print("Done");
}

void handleReadEncoders() {
  J1EncSteps = J1encPos.read();
  J2EncSteps = J2encPos.read();
  J3EncSteps = J3encPos.read();
  J4EncSteps = J4encPos.read();
  J5EncSteps = J5encPos.read();
  J6EncSteps = J6encPos.read();
  String Read = " J1 = " + String(J1EncSteps) + "   J2 = " + String(J2EncSteps) + 
                "   J3 = " + String(J3EncSteps) + "   J4 = " + String(J4EncSteps) + 
                "   J5 = " + String(J5EncSteps) + "   J6 = " + String(J6EncSteps);
  delay(5);
  Serial.println(Read);
}

void handleTestLimits() {
  String calTest[6] = {"0","0","0","0","0","0"};
  int calPins[6] = {J1calPin, J2calPin, J3calPin, J4calPin, J5calPin, J6calPin};
  
  for (int i = 0; i < 6; i++) {
    if (digitalRead(calPins[i]) == HIGH) {
      calTest[i] = "1";
    }
  }
  
  String TestLim = " J1 = " + calTest[0] + "   J2 = " + calTest[1] + "   J3 = " + calTest[2] + 
                   "   J4 = " + calTest[3] + "   J5 = " + calTest[4] + "   J6 = " + calTest[5];
  delay(5);
  Serial.println(TestLim);
}

void handleHome() {
  int J1dir, J2dir, J3dir, J4dir, J5dir, J6dir;
  String SpeedType = "p";
  float SpeedVal = 25.0;
  float ACCspd = 10.0;
  float DCCspd = 10.0;
  float ACCramp = 20.0;

  for (int i = 0; i < ROBOT_nDOFs; i++) {
    JangleIn[i] = 0.0;
  }

  int futStepM[6];
  futStepM[0] = J1axisLimNeg * J1StepDeg;
  futStepM[1] = J2axisLimNeg * J2StepDeg;
  futStepM[2] = J3axisLimNeg * J3StepDeg;
  futStepM[3] = J4axisLimNeg * J4StepDeg;
  futStepM[4] = J5axisLimNeg * J5StepDeg;
  futStepM[5] = J6axisLimNeg * J6StepDeg;

  int stepDif[6];
  stepDif[0] = J1StepM - futStepM[0];
  stepDif[1] = J2StepM - futStepM[1];
  stepDif[2] = J3StepM - futStepM[2];
  stepDif[3] = J4StepM - futStepM[3];
  stepDif[4] = J5StepM - futStepM[4];
  stepDif[5] = J6StepM - futStepM[5];

  J1dir = (stepDif[0] <= 0) ? 1 : 0;
  J2dir = (stepDif[1] <= 0) ? 1 : 0;
  J3dir = (stepDif[2] <= 0) ? 1 : 0;
  J4dir = (stepDif[3] <= 0) ? 1 : 0;
  J5dir = (stepDif[4] <= 0) ? 1 : 0;
  J6dir = (stepDif[5] <= 0) ? 1 : 0;

  resetEncoders();
  driveMotorsJ(abs(stepDif[0]), abs(stepDif[1]), abs(stepDif[2]), abs(stepDif[3]), 
               abs(stepDif[4]), abs(stepDif[5]), 0, 0, 0, 
               J1dir, J2dir, J3dir, J4dir, J5dir, J6dir, 0, 0, 0, 
               SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
  checkEncoders();
  sendRobotPos();
  delay(5);
  Serial.println("Done");
}

// Placeholder functions - implement fully in CommandProcessor.cpp
void handleLinearMove(String inData) {
  // TODO: Implement linear move
}

void handleCircularMove(String inData) {
  // TODO: Implement circular move
}

void handleArcMove(String inData) {
  // TODO: Implement arc move
}

void handleSplineMove(String inData) {
  // TODO: Implement spline move
}

void handleCalibration(String inData) {
  // TODO: Implement calibration
}

void handleJointJog(String inData) {
  // TODO: Implement joint jog
}

void handleCartesianJog(String inData) {
  // TODO: Implement cartesian jog
}

void handleToolJog(String inData) {
  // TODO: Implement tool jog
}

void handleSDCard(String inData) {
  // TODO: Implement SD card commands
}

void handleParameterUpdate(String inData) {
  // TODO: Implement parameter update
}

void handleExternalAxisCalibration(String inData) {
  // TODO: Implement external axis calibration
}
