// Communication: Modbus master queries and serial command buffering.
// (Part of the AR4 sketch - see AR4_config.h for shared declarations.)

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//COMMUNICATIONS
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////



int32_t modbusQuerry(String inData, int function) {
  int32_t result;
  int32_t response;
  int32_t response2;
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
      response = -1;
      return response;
    }
  } else if (function == 2) {
    result = node.readDiscreteInputs(MBaddress, 1);
    if (result == node.ku8MBSuccess) {
      response = node.getResponseBuffer(0);
      return response;
    } else {
      response = -1;
      return response;
    }
  } else if (function == 3) {
    result = node.readHoldingRegisters(MBaddress, MBval);
    if (result == node.ku8MBSuccess) {
      response = node.getResponseBuffer(0);
      return response;
    } else {
      response = -1;
      return response;
    }
  } else if (function == 4) {
    result = node.readInputRegisters(MBaddress, MBval);
    if (result == node.ku8MBSuccess) {
      response = node.getResponseBuffer(0);
      return response;
    } else {
      response = -1;
      return response;
    }
  } else if (function == 15) {
    result = node.writeSingleCoil(MBaddress, MBval);
    if (result == node.ku8MBSuccess) {
      response = 1;
      return response;
    } else {
      response = -1;
      return response;
    }
  } else if (function == 6) {
    result = node.writeSingleRegister(MBaddress, MBval);
    if (result == node.ku8MBSuccess) {
      response = 1;
      return response;
    } else {
      response = -1;
      return response;
    }
  } else {
    response = -1;
    return response;
  }
}



/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//READ DATA
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


void processSerial() {
  if (Serial.available() > 0 and cmdBuffer3 == "") {
    char recieved = Serial.read();
    recData += recieved;
    // Process message when new line character is recieved
    if (recieved == '\n') {
      //place data in last position
      cmdBuffer3 = recData;
      //determine if move command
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
        //close serial so next command can be read in
        if (Alarm == "0") {
          sendRobotPosSpline();
        } else {
          Serial.println(Alarm);
          Alarm = "0";
        }
      }

      recData = "";  // Clear recieved buffer

      shiftCMDarray();


      //if second position is empty and first move command read in process second move ahead of time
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
                //close serial so next command can be read in
                delay(5);
                if (Alarm == "0") {
                  sendRobotPosSpline();
                } else {
                  Serial.println(Alarm);
                  Alarm = "0";
                }
              }
              recData = "";  // Clear recieved buffer
            }
          }
        }
      }
    }
  }
}


void shiftCMDarray() {
  if (cmdBuffer1 == "") {
    //shift 2 to 1
    cmdBuffer1 = cmdBuffer2;
    cmdBuffer2 = "";
  }
  if (cmdBuffer2 == "") {
    //shift 3 to 2
    cmdBuffer2 = cmdBuffer3;
    cmdBuffer3 = "";
  }
  if (cmdBuffer1 == "") {
    //shift 2 to 1
    cmdBuffer1 = cmdBuffer2;
    cmdBuffer2 = "";
  }
}


void EstopProg() {
  estopActive = true;
  flag = "EB";
  sendRobotPos();
}

