/*  AR4 Robot Control Software - Communication Implementation
    Copyright (c) 2024, Chris Annin
    All rights reserved.
*/

#include "Communication.h"
#include "RobotState.h"

//=============================================================================
// GLOBALS
//=============================================================================

String cmdBuffer1 = "";
String cmdBuffer2 = "";
String cmdBuffer3 = "";
String inData = "";
String recData = "";
String moveSequence = "";
ModbusMaster node;

//=============================================================================
// INITIALIZATION
//=============================================================================

void initCommunication() {
  Serial.begin(9600);
  Serial8.begin(38400);
  node.begin(1, Serial8);
  
  cmdBuffer1 = "";
  cmdBuffer2 = "";
  cmdBuffer3 = "";
  moveSequence = "";
}

//=============================================================================
// SERIAL PROCESSING
//=============================================================================

void processSerial() {
  if (Serial.available() > 0 and cmdBuffer3 == "") {
    char recieved = Serial.read();
    recData += recieved;
    
    if (recieved == '\n') {
      cmdBuffer3 = recData;
      recData.trim();
      String procCMDtype = recData.substring(0, 2);
      
      if (procCMDtype == "SS") {
        splineTrue = false;
        splineEndReceived = true;
      }
      
      if (splineTrue == true) {
        if (moveSequence == "") {
          moveSequence = "firsMoveActive";
        }
        if (Alarm == "0") {
          sendRobotPosSpline();
        } else {
          Serial.println(Alarm);
          Alarm = "0";
        }
      }

      recData = "";
      shiftCMDarray();

      if (procCMDtype == "MS" and moveSequence == "firsMoveActive" and cmdBuffer2 == "" and cmdBuffer1 != "" and splineTrue == true) {
        moveSequence = "secondMoveProcessed";
        while (cmdBuffer2 == "") {
          if (Serial.available() > 0) {
            char recieved = Serial.read();
            recData += recieved;
            if (recieved == '\n') {
              cmdBuffer2 = recData;
              recData.trim();
              procCMDtype = recData.substring(0, 2);
              if (procCMDtype == "MS") {
                delay(5);
                if (Alarm == "0") {
                  sendRobotPosSpline();
                } else {
                  Serial.println(Alarm);
                  Alarm = "0";
                }
              }
              recData = "";
            }
          }
        }
      }
    }
  }
}

void shiftCMDarray() {
  if (cmdBuffer1 == "") {
    cmdBuffer1 = cmdBuffer2;
    cmdBuffer2 = "";
  }
  if (cmdBuffer2 == "") {
    cmdBuffer2 = cmdBuffer3;
    cmdBuffer3 = "";
  }
  if (cmdBuffer1 == "") {
    cmdBuffer1 = cmdBuffer2;
    cmdBuffer2 = "";
  }
}

//=============================================================================
// MODBUS
//=============================================================================

int32_t modbusQuerry(String inData, int function) {
  int32_t result;
  int32_t response;
  int slaveIdIndex = inData.indexOf('A');
  int MBaddressIndex = inData.indexOf('B');
  int MBvalIndex = inData.indexOf('C');
  int SlaveID = inData.substring(slaveIdIndex + 1, MBaddressIndex).toInt();
  int MBaddress = inData.substring(MBaddressIndex + 1, MBvalIndex).toInt();
  int MBval = inData.substring(MBvalIndex + 1).toInt();
  
  node = ModbusMaster();
  node.begin(SlaveID, Serial8);
  
  if (function == 1) {
    result = node.readCoils(MBaddress, 1);
    if (result == node.ku8MBSuccess) {
      response = node.getResponseBuffer(0);
      return response;
    } else {
      return -1;
    }
  } else if (function == 2) {
    result = node.readDiscreteInputs(MBaddress, 1);
    if (result == node.ku8MBSuccess) {
      response = node.getResponseBuffer(0);
      return response;
    } else {
      return -1;
    }
  } else if (function == 3) {
    result = node.readHoldingRegisters(MBaddress, MBval);
    if (result == node.ku8MBSuccess) {
      response = node.getResponseBuffer(0);
      return response;
    } else {
      return -1;
    }
  } else if (function == 4) {
    result = node.readInputRegisters(MBaddress, MBval);
    if (result == node.ku8MBSuccess) {
      response = node.getResponseBuffer(0);
      return response;
    } else {
      return -1;
    }
  } else if (function == 15) {
    result = node.writeSingleCoil(MBaddress, MBval);
    if (result == node.ku8MBSuccess) {
      return 1;
    } else {
      return -1;
    }
  } else if (function == 6) {
    result = node.writeSingleRegister(MBaddress, MBval);
    if (result == node.ku8MBSuccess) {
      return 1;
    } else {
      return -1;
    }
  } else {
    return -1;
  }
}

//=============================================================================
// EMERGENCY STOP
//=============================================================================

void EstopProg() {
  estopActive = true;
  flag = "EB";
  sendRobotPos();
}
