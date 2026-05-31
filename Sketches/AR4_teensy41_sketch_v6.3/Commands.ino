// Command handlers: one function per serial command, dispatched from loop().
// (Part of the AR4 sketch - see AR4_config.h for shared declarations.)

// BA - modbusReadHoldingReg
void cmd_modbusReadHoldingReg() {
  int32_t result = modbusQuerry(inData, 3);
  if (result == -1) {
    Serial.println("Modbus Error");
  } else {
    Serial.println(result);
  }
}

// BB - modbusReadCoil
void cmd_modbusReadCoil() {
  int32_t result = modbusQuerry(inData, 1);
  if (result == -1) {
    Serial.println("Modbus Error");
  } else {
    Serial.println(result);
  }
}

// BC - modbusReadInput
void cmd_modbusReadInput() {
  int32_t result = modbusQuerry(inData, 2);
  if (result == -1) {
    Serial.println("Modbus Error");
  } else {
    Serial.println(result);
  }
}

// BD - modbusReadInputReg
void cmd_modbusReadInputReg() {
  int32_t result = modbusQuerry(inData, 4);
  if (result == -1) {
    Serial.println("Modbus Error");
  } else {
    Serial.println(result);
  }
}

// BE - modbusWriteCoil
void cmd_modbusWriteCoil() {
  int32_t result = modbusQuerry(inData, 15);
  if (result == -1) {
    Serial.println("Modbus Error");
  } else {
    Serial.println("Write Success");
  }
}

// BF - modbusWriteReg
void cmd_modbusWriteReg() {
  int32_t result = modbusQuerry(inData, 6);
  if (result == -1) {
    Serial.println("Modbus Error");
  } else {
    Serial.println("Write Success");
  }
}

// MQ - modbusQueryDrive
void cmd_modbusQueryDrive() {
  uint8_t result;
  int16_t highRegister;

  // Modbus read
  result = node.readHoldingRegisters(0x1207, 2);

  if (result == node.ku8MBSuccess) {

    highRegister = node.getResponseBuffer(0);
    Serial.println(highRegister);

  } else {
    Serial.println("Modbus error: ");
    //Serial.println(result, HEX);
  }

  delay(1000);
}

// HD - modbusHomeDrive
void cmd_modbusHomeDrive() {
  uint8_t result;

  // Address and value to write
  uint16_t registerAddress1 = 0x020D;  // P0213 - DI3
  uint16_t registerAddress2 = 0x020C;  // P0212 - DI2
  //uint16_t registerAddress = 0x1207;  // P1807 - absolute position counter
  uint16_t valueOn = 1;   // Value to write to the register
  uint16_t valueOff = 0;  // Value to write to the register

  // Write the value to the register
  result = node.writeSingleRegister(registerAddress1, valueOn);
  delay(50);
  result = node.writeSingleRegister(registerAddress2, valueOn);
  delay(50);
  result = node.writeSingleRegister(registerAddress1, valueOff);
  delay(50);
  result = node.writeSingleRegister(registerAddress2, valueOff);

  if (result == node.ku8MBSuccess) {
    Serial.println("Write successful");
  } else {
    //Serial.println("Modbus Error: ");
    Serial.println(result, HEX);
  }

  delay(50);
}

// RR - modbusResetDrive
void cmd_modbusResetDrive() {
  uint8_t result;

  // Address and value to write
  uint16_t registerAddress1 = 0x020D;  // P0213 - DI3 INPUT
  uint16_t registerAddress2 = 0x0203;  // P0203 - DI3 FUNCTION SELECTION

  uint16_t valueOn = 1;
  uint16_t valueOff = 0;
  uint16_t homingMode = 33;
  uint16_t resetMode = 2;


  result = node.writeSingleRegister(registerAddress2, resetMode);
  delay(50);
  result = node.writeSingleRegister(registerAddress1, valueOn);
  delay(50);
  result = node.writeSingleRegister(registerAddress2, homingMode);
  delay(50);


  if (result == node.ku8MBSuccess) {
    Serial.println("Write successful");
  } else {
    Serial.println("fail");
  }

  delay(50);
}

// FR - modbusFaultReset
void cmd_modbusFaultReset() {
  uint8_t result;

  // Address and value to write
  uint16_t registerAddress1 = 0x0B01;  // P1101 - fault reset

  uint16_t valueOn = 1;
  uint16_t valueOff = 0;

  result = node.writeSingleRegister(registerAddress1, valueOn);
  delay(50);
  result = node.writeSingleRegister(registerAddress1, valueOff);
  delay(50);


  if (result == node.ku8MBSuccess) {
    Serial.println("Write successful");
  } else {
    Serial.println("fail");
  }

  delay(50);
}

// SL - splineStart
void cmd_splineStart() {
  splineTrue = true;
  delay(5);
  Serial.print("SL");
  moveSequence = "";
  flag = "";
  rndTrue = false;
  splineEndReceived = false;
}

// SS - splineStop
void cmd_splineStop() {
  delay(5);
  sendRobotPos();
  splineTrue = false;
  splineEndReceived = false;
}

// CL - closeSerial
void cmd_closeSerial() {
  delay(5);
  Serial.end();
}

// TL - testLimitSwitches
void cmd_testLimitSwitches() {

  String J1calTest = "0";
  String J2calTest = "0";
  String J3calTest = "0";
  String J4calTest = "0";
  String J5calTest = "0";
  String J6calTest = "0";

  if (digitalRead(jointCalPin[0]) == HIGH) {
    J1calTest = "1";
  }
  if (digitalRead(jointCalPin[1]) == HIGH) {
    J2calTest = "1";
  }
  if (digitalRead(jointCalPin[2]) == HIGH) {
    J3calTest = "1";
  }
  if (digitalRead(jointCalPin[3]) == HIGH) {
    J4calTest = "1";
  }
  if (digitalRead(jointCalPin[4]) == HIGH) {
    J5calTest = "1";
  }
  if (digitalRead(jointCalPin[5]) == HIGH) {
    J6calTest = "1";
  }
  String TestLim = " J1 = " + J1calTest + "   J2 = " + J2calTest + "   J3 = " + J3calTest + "   J4 = " + J4calTest + "   J5 = " + J5calTest + "   J6 = " + J6calTest;
  delay(5);
  Serial.println(TestLim);
}

// SE - setEncoders1000
void cmd_setEncoders1000() {
  J1encPos.write(1000);
  J2encPos.write(1000);
  J3encPos.write(1000);
  J4encPos.write(1000);
  J5encPos.write(1000);
  J6encPos.write(1000);
  delay(5);
  Serial.print("Done");
}

// RE - readEncoders
void cmd_readEncoders() {
  jointEncSteps[0] = J1encPos.read();
  jointEncSteps[1] = J2encPos.read();
  jointEncSteps[2] = J3encPos.read();
  jointEncSteps[3] = J4encPos.read();
  jointEncSteps[4] = J5encPos.read();
  jointEncSteps[5] = J6encPos.read();
  String Read = " J1 = " + String(jointEncSteps[0]) + "   J2 = " + String(jointEncSteps[1]) + "   J3 = " + String(jointEncSteps[2]) + "   J4 = " + String(jointEncSteps[3]) + "   J5 = " + String(jointEncSteps[4]) + "   J6 = " + String(jointEncSteps[5]);
  delay(5);
  Serial.println(Read);
}

// RP - requestPosition
void cmd_requestPosition() {
  //close serial so next command can be read in
  delay(5);
  if (Alarm == "0") {
    sendRobotPos();
  } else {
    Serial.println(Alarm);
    Alarm = "0";
  }
}

// HM - homePosition
void cmd_homePosition() {

  int J1dir = 1;
  int J2dir = 1;
  int J3dir = 1;
  int J4dir = 1;
  int J5dir = 1;
  int J6dir = 1;
  int J7dir = 1;
  int J8dir = 1;
  int J9dir = 1;


  String SpeedType = "p";
  float SpeedVal = 25.0;
  float ACCspd = 10.0;
  float DCCspd = 10.0;
  float ACCramp = 20.0;

  JangleIn[0] = 0.00;
  JangleIn[1] = 0.00;
  JangleIn[2] = 0.00;
  JangleIn[3] = 0.00;
  JangleIn[4] = 0.00;
  JangleIn[5] = 0.00;


  //calc destination motor steps
  int J1futStepM = jointAxisLimNeg[0] * jointStepDeg[0];
  int J2futStepM = jointAxisLimNeg[1] * jointStepDeg[1];
  int J3futStepM = jointAxisLimNeg[2] * jointStepDeg[2];
  int J4futStepM = jointAxisLimNeg[3] * jointStepDeg[3];
  int J5futStepM = jointAxisLimNeg[4] * jointStepDeg[4];
  int J6futStepM = jointAxisLimNeg[5] * jointStepDeg[5];

  //calc delta from current to destination
  int J1stepDif = jointStepM[0] - J1futStepM;
  int J2stepDif = jointStepM[1] - J2futStepM;
  int J3stepDif = jointStepM[2] - J3futStepM;
  int J4stepDif = jointStepM[3] - J4futStepM;
  int J5stepDif = jointStepM[4] - J5futStepM;
  int J6stepDif = jointStepM[5] - J6futStepM;
  int J7stepDif = 0;
  int J8stepDif = 0;
  int J9stepDif = 0;

  //determine motor directions
  J1dir = (J1stepDif <= 0) ? 1 : 0;
  J2dir = (J2stepDif <= 0) ? 1 : 0;
  J3dir = (J3stepDif <= 0) ? 1 : 0;
  J4dir = (J4stepDif <= 0) ? 1 : 0;
  J5dir = (J5stepDif <= 0) ? 1 : 0;
  J6dir = (J6stepDif <= 0) ? 1 : 0;
  J7dir = 0;
  J8dir = 0;
  J9dir = 0;



  resetEncoders();
  driveMotorsJ(abs(J1stepDif), abs(J2stepDif), abs(J3stepDif), abs(J4stepDif), abs(J5stepDif), abs(J6stepDif), abs(J7stepDif), abs(J8stepDif), abs(J9stepDif), J1dir, J2dir, J3dir, J4dir, J5dir, J6dir, J7dir, J8dir, J9dir, SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
  checkEncoders();
  sendRobotPos();
  delay(5);
  Serial.println("Done");
}

// CP - correctPosition
void cmd_correctPosition() {
  correctRobotPos();
}

// UP - updateParams
void cmd_updateParams() {
  int TFxStart = inData.indexOf('A');
  int TFyStart = inData.indexOf('B');
  int TFzStart = inData.indexOf('C');
  int TFrzStart = inData.indexOf('D');
  int TFryStart = inData.indexOf('E');
  int TFrxStart = inData.indexOf('F');

  int J1motDirStart = inData.indexOf('G');
  int J2motDirStart = inData.indexOf('H');
  int J3motDirStart = inData.indexOf('I');
  int J4motDirStart = inData.indexOf('J');
  int J5motDirStart = inData.indexOf('K');
  int J6motDirStart = inData.indexOf('L');
  int J7motDirStart = inData.indexOf('M');
  int J8motDirStart = inData.indexOf('N');
  int J9motDirStart = inData.indexOf('O');

  int J1calDirStart = inData.indexOf('P');
  int J2calDirStart = inData.indexOf('Q');
  int J3calDirStart = inData.indexOf('R');
  int J4calDirStart = inData.indexOf('S');
  int J5calDirStart = inData.indexOf('T');
  int J6calDirStart = inData.indexOf('U');
  int J7calDirStart = inData.indexOf('V');
  int J8calDirStart = inData.indexOf('W');
  int J9calDirStart = inData.indexOf('X');

  int J1PosLimStart = inData.indexOf('Y');
  int J1NegLimStart = inData.indexOf('Z');
  int J2PosLimStart = inData.indexOf('a');
  int J2NegLimStart = inData.indexOf('b');
  int J3PosLimStart = inData.indexOf('c');
  int J3NegLimStart = inData.indexOf('d');
  int J4PosLimStart = inData.indexOf('e');
  int J4NegLimStart = inData.indexOf('f');
  int J5PosLimStart = inData.indexOf('g');
  int J5NegLimStart = inData.indexOf('h');
  int J6PosLimStart = inData.indexOf('i');
  int J6NegLimStart = inData.indexOf('j');

  int J1StepDegStart = inData.indexOf('k');
  int J2StepDegStart = inData.indexOf('l');
  int J3StepDegStart = inData.indexOf('m');
  int J4StepDegStart = inData.indexOf('n');
  int J5StepDegStart = inData.indexOf('o');
  int J6StepDegStart = inData.indexOf('p');

  int J1EncMultStart = inData.indexOf('q');
  int J2EncMultStart = inData.indexOf('r');
  int J3EncMultStart = inData.indexOf('s');
  int J4EncMultStart = inData.indexOf('t');
  int J5EncMultStart = inData.indexOf('u');
  int J6EncMultStart = inData.indexOf('v');

  int J1tDHparStart = inData.indexOf('w');
  int J2tDHparStart = inData.indexOf('x');
  int J3tDHparStart = inData.indexOf('y');
  int J4tDHparStart = inData.indexOf('z');
  int J5tDHparStart = inData.indexOf('!');
  int J6tDHparStart = inData.indexOf('@');

  int J1uDHparStart = inData.indexOf('#');
  int J2uDHparStart = inData.indexOf('$');
  int J3uDHparStart = inData.indexOf('%');
  int J4uDHparStart = inData.indexOf('^');
  int J5uDHparStart = inData.indexOf('&');
  int J6uDHparStart = inData.indexOf('*');

  int J1dDHparStart = inData.indexOf('(');
  int J2dDHparStart = inData.indexOf(')');
  int J3dDHparStart = inData.indexOf('+');
  int J4dDHparStart = inData.indexOf('=');
  int J5dDHparStart = inData.indexOf(',');
  int J6dDHparStart = inData.indexOf('_');

  int J1aDHparStart = inData.indexOf('<');
  int J2aDHparStart = inData.indexOf('>');
  int J3aDHparStart = inData.indexOf('?');
  int J4aDHparStart = inData.indexOf('{');
  int J5aDHparStart = inData.indexOf('}');
  int J6aDHparStart = inData.indexOf('~');

  Robot_Kin_Tool[0] = inData.substring(TFxStart + 1, TFyStart).toFloat();
  Robot_Kin_Tool[1] = inData.substring(TFyStart + 1, TFzStart).toFloat();
  Robot_Kin_Tool[2] = inData.substring(TFzStart + 1, TFrzStart).toFloat();
  Robot_Kin_Tool[3] = inData.substring(TFrzStart + 1, TFryStart).toFloat() * M_PI / 180;
  Robot_Kin_Tool[4] = inData.substring(TFryStart + 1, TFrxStart).toFloat() * M_PI / 180;
  Robot_Kin_Tool[5] = inData.substring(TFrxStart + 1).toFloat() * M_PI / 180;
  jointMotDir[0] = inData.substring(J1motDirStart + 1, J2motDirStart).toInt();
  jointMotDir[1] = inData.substring(J2motDirStart + 1, J3motDirStart).toInt();
  jointMotDir[2] = inData.substring(J3motDirStart + 1, J4motDirStart).toInt();
  jointMotDir[3] = inData.substring(J4motDirStart + 1, J5motDirStart).toInt();
  jointMotDir[4] = inData.substring(J5motDirStart + 1, J6motDirStart).toInt();
  jointMotDir[5] = inData.substring(J6motDirStart + 1, J7motDirStart).toInt();
  jointMotDir[6] = inData.substring(J7motDirStart + 1, J8motDirStart).toInt();
  jointMotDir[7] = inData.substring(J8motDirStart + 1, J9motDirStart).toInt();
  jointMotDir[8] = inData.substring(J9motDirStart + 1, J1calDirStart).toInt();
  jointCalDir[0] = inData.substring(J1calDirStart + 1, J2calDirStart).toInt();
  jointCalDir[1] = inData.substring(J2calDirStart + 1, J3calDirStart).toInt();
  jointCalDir[2] = inData.substring(J3calDirStart + 1, J4calDirStart).toInt();
  jointCalDir[3] = inData.substring(J4calDirStart + 1, J5calDirStart).toInt();
  jointCalDir[4] = inData.substring(J5calDirStart + 1, J6calDirStart).toInt();
  jointCalDir[5] = inData.substring(J6calDirStart + 1, J7calDirStart).toInt();
  jointCalDir[6] = inData.substring(J7calDirStart + 1, J8calDirStart).toInt();
  jointCalDir[7] = inData.substring(J8calDirStart + 1, J9calDirStart).toInt();
  jointCalDir[8] = inData.substring(J9calDirStart + 1, J1PosLimStart).toInt();
  jointAxisLimPos[0] = inData.substring(J1PosLimStart + 1, J1NegLimStart).toFloat();
  jointAxisLimNeg[0] = inData.substring(J1NegLimStart + 1, J2PosLimStart).toFloat();
  jointAxisLimPos[1] = inData.substring(J2PosLimStart + 1, J2NegLimStart).toFloat();
  jointAxisLimNeg[1] = inData.substring(J2NegLimStart + 1, J3PosLimStart).toFloat();
  jointAxisLimPos[2] = inData.substring(J3PosLimStart + 1, J3NegLimStart).toFloat();
  jointAxisLimNeg[2] = inData.substring(J3NegLimStart + 1, J4PosLimStart).toFloat();
  jointAxisLimPos[3] = inData.substring(J4PosLimStart + 1, J4NegLimStart).toFloat();
  jointAxisLimNeg[3] = inData.substring(J4NegLimStart + 1, J5PosLimStart).toFloat();
  jointAxisLimPos[4] = inData.substring(J5PosLimStart + 1, J5NegLimStart).toFloat();
  jointAxisLimNeg[4] = inData.substring(J5NegLimStart + 1, J6PosLimStart).toFloat();
  jointAxisLimPos[5] = inData.substring(J6PosLimStart + 1, J6NegLimStart).toFloat();
  jointAxisLimNeg[5] = inData.substring(J6NegLimStart + 1, J1StepDegStart).toFloat();

  jointStepDeg[0] = inData.substring(J1StepDegStart + 1, J2StepDegStart).toFloat();
  jointStepDeg[1] = inData.substring(J2StepDegStart + 1, J3StepDegStart).toFloat();
  jointStepDeg[2] = inData.substring(J3StepDegStart + 1, J4StepDegStart).toFloat();
  jointStepDeg[3] = inData.substring(J4StepDegStart + 1, J5StepDegStart).toFloat();
  jointStepDeg[4] = inData.substring(J5StepDegStart + 1, J6StepDegStart).toFloat();
  jointStepDeg[5] = inData.substring(J6StepDegStart + 1, J1EncMultStart).toFloat();

  jointEncMult[0] = inData.substring(J1EncMultStart + 1, J2EncMultStart).toFloat();
  jointEncMult[1] = inData.substring(J2EncMultStart + 1, J3EncMultStart).toFloat();
  jointEncMult[2] = inData.substring(J3EncMultStart + 1, J4EncMultStart).toFloat();
  jointEncMult[3] = inData.substring(J4EncMultStart + 1, J5EncMultStart).toFloat();
  jointEncMult[4] = inData.substring(J5EncMultStart + 1, J6EncMultStart).toFloat();
  jointEncMult[5] = inData.substring(J6EncMultStart + 1, J1tDHparStart).toFloat();

  DHparams[0][0] = inData.substring(J1tDHparStart + 1, J2tDHparStart).toFloat();
  DHparams[1][0] = inData.substring(J2tDHparStart + 1, J3tDHparStart).toFloat();
  DHparams[2][0] = inData.substring(J3tDHparStart + 1, J4tDHparStart).toFloat();
  DHparams[3][0] = inData.substring(J4tDHparStart + 1, J5tDHparStart).toFloat();
  DHparams[4][0] = inData.substring(J5tDHparStart + 1, J6tDHparStart).toFloat();
  DHparams[5][0] = inData.substring(J6tDHparStart + 1, J1uDHparStart).toFloat();

  DHparams[0][1] = inData.substring(J1uDHparStart + 1, J2uDHparStart).toFloat();
  DHparams[1][1] = inData.substring(J2uDHparStart + 1, J3uDHparStart).toFloat();
  DHparams[2][1] = inData.substring(J3uDHparStart + 1, J4uDHparStart).toFloat();
  DHparams[3][1] = inData.substring(J4uDHparStart + 1, J5uDHparStart).toFloat();
  DHparams[4][1] = inData.substring(J5uDHparStart + 1, J6uDHparStart).toFloat();
  DHparams[5][1] = inData.substring(J6uDHparStart + 1, J1dDHparStart).toFloat();

  DHparams[0][2] = inData.substring(J1dDHparStart + 1, J2dDHparStart).toFloat();
  DHparams[1][2] = inData.substring(J2dDHparStart + 1, J3dDHparStart).toFloat();
  DHparams[2][2] = inData.substring(J3dDHparStart + 1, J4dDHparStart).toFloat();
  DHparams[3][2] = inData.substring(J4dDHparStart + 1, J5dDHparStart).toFloat();
  DHparams[4][2] = inData.substring(J5dDHparStart + 1, J6dDHparStart).toFloat();
  DHparams[5][2] = inData.substring(J6dDHparStart + 1, J1aDHparStart).toFloat();

  DHparams[0][3] = inData.substring(J1aDHparStart + 1, J2aDHparStart).toFloat();
  DHparams[1][3] = inData.substring(J2aDHparStart + 1, J3aDHparStart).toFloat();
  DHparams[2][3] = inData.substring(J3aDHparStart + 1, J4aDHparStart).toFloat();
  DHparams[3][3] = inData.substring(J4aDHparStart + 1, J5aDHparStart).toFloat();
  DHparams[4][3] = inData.substring(J5aDHparStart + 1, J6aDHparStart).toFloat();
  DHparams[5][3] = inData.substring(J6aDHparStart + 1).toFloat();


  //define total axis travel
  jointAxisLim[0] = jointAxisLimPos[0] + jointAxisLimNeg[0];
  jointAxisLim[1] = jointAxisLimPos[1] + jointAxisLimNeg[1];
  jointAxisLim[2] = jointAxisLimPos[2] + jointAxisLimNeg[2];
  jointAxisLim[3] = jointAxisLimPos[3] + jointAxisLimNeg[3];
  jointAxisLim[4] = jointAxisLimPos[4] + jointAxisLimNeg[4];
  jointAxisLim[5] = jointAxisLimPos[5] + jointAxisLimNeg[5];

  //steps full movement of each axis
  jointStepLim[0] = jointAxisLim[0] * jointStepDeg[0];
  jointStepLim[1] = jointAxisLim[1] * jointStepDeg[1];
  jointStepLim[2] = jointAxisLim[2] * jointStepDeg[2];
  jointStepLim[3] = jointAxisLim[3] * jointStepDeg[3];
  jointStepLim[4] = jointAxisLim[4] * jointStepDeg[4];
  jointStepLim[5] = jointAxisLim[5] * jointStepDeg[5];

  //step and axis zero
  jointZeroStep[0] = jointAxisLimNeg[0] * jointStepDeg[0];
  jointZeroStep[1] = jointAxisLimNeg[1] * jointStepDeg[1];
  jointZeroStep[2] = jointAxisLimNeg[2] * jointStepDeg[2];
  jointZeroStep[3] = jointAxisLimNeg[3] * jointStepDeg[3];
  jointZeroStep[4] = jointAxisLimNeg[4] * jointStepDeg[4];
  jointZeroStep[5] = jointAxisLimNeg[5] * jointStepDeg[5];

  Serial.print("Done");
}

// CE - calibrateExternalAxis
void cmd_calibrateExternalAxis() {
  int J7lengthStart = inData.indexOf('A');
  int J7rotStart = inData.indexOf('B');
  int J7stepsStart = inData.indexOf('C');
  int J8lengthStart = inData.indexOf('D');
  int J8rotStart = inData.indexOf('E');
  int J8stepsStart = inData.indexOf('F');
  int J9lengthStart = inData.indexOf('G');
  int J9rotStart = inData.indexOf('H');
  int J9stepsStart = inData.indexOf('I');

  J7length = inData.substring(J7lengthStart + 1, J7rotStart).toFloat();
  J7rot = inData.substring(J7rotStart + 1, J7stepsStart).toFloat();
  J7steps = inData.substring(J7stepsStart + 1, J8lengthStart).toFloat();

  J8length = inData.substring(J8lengthStart + 1, J8rotStart).toFloat();
  J8rot = inData.substring(J8rotStart + 1, J8stepsStart).toFloat();
  J8steps = inData.substring(J8stepsStart + 1, J9lengthStart).toFloat();

  J9length = inData.substring(J9lengthStart + 1, J9rotStart).toFloat();
  J9rot = inData.substring(J9rotStart + 1, J9stepsStart).toFloat();
  J9steps = inData.substring(J9stepsStart + 1).toFloat();

  jointAxisLimNeg[6] = 0;
  jointAxisLimPos[6] = J7length;
  jointAxisLim[6] = jointAxisLimPos[6] + jointAxisLimNeg[6];
  jointStepDeg[6] = J7steps / J7rot;
  jointStepLim[6] = jointAxisLim[6] * jointStepDeg[6];

  jointAxisLimNeg[7] = 0;
  jointAxisLimPos[7] = J8length;
  jointAxisLim[7] = jointAxisLimPos[7] + jointAxisLimNeg[7];
  jointStepDeg[7] = J8steps / J8rot;
  jointStepLim[7] = jointAxisLim[7] * jointStepDeg[7];

  jointAxisLimNeg[8] = 0;
  jointAxisLimPos[8] = J9length;
  jointAxisLim[8] = jointAxisLimPos[8] + jointAxisLimNeg[8];
  jointStepDeg[8] = J9steps / J9rot;
  jointStepLim[8] = jointAxisLim[8] * jointStepDeg[8];

  delay(5);
  Serial.print("Done");
}

// Z7 - zeroJ7
void cmd_zeroJ7() {
  jointStepM[6] = 0;
  sendRobotPos();
}

// Z8 - zeroJ8
void cmd_zeroJ8() {
  jointStepM[7] = 0;
  sendRobotPos();
}

// Z9 - zeroJ9
void cmd_zeroJ9() {
  jointStepM[8] = 0;
  sendRobotPos();
}

// WT - waitTime
void cmd_waitTime() {
  int WTstart = inData.indexOf('S');
  float WaitTime = inData.substring(WTstart + 1).toFloat();
  int WaitTimeMS = WaitTime * 1000;
  delay(WaitTimeMS);
  Serial.println("WTdone");
}

// ON - outputOn
void cmd_outputOn() {
  int ONstart = inData.indexOf('X');
  int outputNum = inData.substring(ONstart + 1).toInt();
  digitalWrite(outputNum, HIGH);
  delay(5);
  Serial.println("Done");
}

// OF - outputOff
void cmd_outputOff() {
  int ONstart = inData.indexOf('X');
  int outputNum = inData.substring(ONstart + 1).toInt();
  digitalWrite(outputNum, LOW);
  delay(5);
  Serial.println("Done");
}

// WJ - waitModbusCoil
void cmd_waitModbusCoil() {
  int32_t result = -2;
  String MBquery = "";
  int slaveIndex = inData.indexOf('A');
  int inputIndex = inData.indexOf('B');
  int valueIndex = inData.indexOf('C');
  int timoutIndex = inData.indexOf('D');
  int slaveID = inData.substring(slaveIndex + 1, inputIndex).toInt();
  int input = inData.substring(inputIndex + 1, valueIndex).toInt();
  int value = inData.substring(valueIndex + 1, timoutIndex).toInt();
  int timeout = inData.substring(timoutIndex + 1).toInt();
  unsigned long timeoutMillis = timeout * 1000;
  unsigned long startTime = millis();
  MBquery = "A" + String(slaveID) + "B" + String(input) + "C1";
  while ((millis() - startTime < timeoutMillis) && (result != value)) {
    result = modbusQuerry(MBquery, 1);
    delay(100);
  }
  delay(5);
  Serial.print("Done");
}

// WK - waitModbusInput
void cmd_waitModbusInput() {
  int32_t result = -2;
  String MBquery = "";
  int slaveIndex = inData.indexOf('A');
  int inputIndex = inData.indexOf('B');
  int valueIndex = inData.indexOf('C');
  int timoutIndex = inData.indexOf('D');
  int slaveID = inData.substring(slaveIndex + 1, inputIndex).toInt();
  int input = inData.substring(inputIndex + 1, valueIndex).toInt();
  int value = inData.substring(valueIndex + 1, timoutIndex).toInt();
  int timeout = inData.substring(timoutIndex + 1).toInt();
  unsigned long timeoutMillis = timeout * 1000;
  unsigned long startTime = millis();
  MBquery = "A" + String(slaveID) + "B" + String(input) + "C1";
  while ((millis() - startTime < timeoutMillis) && (result != value)) {
    result = modbusQuerry(MBquery, 2);
    delay(100);
  }
  delay(5);
  Serial.print("Done");
}

// SC - setModbusCoil
void cmd_setModbusCoil() {
  int32_t result = -2;
  String MBquery = "";
  int slaveIndex = inData.indexOf('A');
  int inputIndex = inData.indexOf('B');
  int valueIndex = inData.indexOf('C');
  int slaveID = inData.substring(slaveIndex + 1, inputIndex).toInt();
  int input = inData.substring(inputIndex + 1, valueIndex).toInt();
  int value = inData.substring(valueIndex + 1).toInt();
  MBquery = "A" + String(slaveID) + "B" + String(input) + "C" + String(value);
  result = modbusQuerry(MBquery, 15);
  delay(5);
  Serial.println(result);
}

// SO - setModbusRegister
void cmd_setModbusRegister() {
  int32_t result = -2;
  String MBquery = "";
  int slaveIndex = inData.indexOf('A');
  int inputIndex = inData.indexOf('B');
  int valueIndex = inData.indexOf('C');
  int slaveID = inData.substring(slaveIndex + 1, inputIndex).toInt();
  int input = inData.substring(inputIndex + 1, valueIndex).toInt();
  int value = inData.substring(valueIndex + 1).toInt();
  MBquery = "A" + String(slaveID) + "B" + String(input) + "C" + String(value);
  result = modbusQuerry(MBquery, 6);
  delay(5);
  Serial.println(result);
}

// SP - sendPosition
void cmd_sendPosition() {
  int J1angStart = inData.indexOf('A');
  int J2angStart = inData.indexOf('B');
  int J3angStart = inData.indexOf('C');
  int J4angStart = inData.indexOf('D');
  int J5angStart = inData.indexOf('E');
  int J6angStart = inData.indexOf('F');
  int J7angStart = inData.indexOf('G');
  int J8angStart = inData.indexOf('H');
  int J9angStart = inData.indexOf('I');
  jointStepM[0] = ((inData.substring(J1angStart + 1, J2angStart).toFloat()) + jointAxisLimNeg[0]) * jointStepDeg[0];
  jointStepM[1] = ((inData.substring(J2angStart + 1, J3angStart).toFloat()) + jointAxisLimNeg[1]) * jointStepDeg[1];
  jointStepM[2] = ((inData.substring(J3angStart + 1, J4angStart).toFloat()) + jointAxisLimNeg[2]) * jointStepDeg[2];
  jointStepM[3] = ((inData.substring(J4angStart + 1, J5angStart).toFloat()) + jointAxisLimNeg[3]) * jointStepDeg[3];
  jointStepM[4] = ((inData.substring(J5angStart + 1, J6angStart).toFloat()) + jointAxisLimNeg[4]) * jointStepDeg[4];
  jointStepM[5] = ((inData.substring(J6angStart + 1, J7angStart).toFloat()) + jointAxisLimNeg[5]) * jointStepDeg[5];
  jointStepM[6] = ((inData.substring(J7angStart + 1, J8angStart).toFloat()) + jointAxisLimNeg[6]) * jointStepDeg[6];
  jointStepM[7] = ((inData.substring(J8angStart + 1, J9angStart).toFloat()) + jointAxisLimNeg[7]) * jointStepDeg[7];
  jointStepM[8] = ((inData.substring(J9angStart + 1).toFloat()) + jointAxisLimNeg[8]) * jointStepDeg[8];
  delay(5);
  Serial.println("Done");
}

// TM - echoTestMessage
void cmd_echoTestMessage() {
  int J1start = inData.indexOf('A');
  int J2start = inData.indexOf('B');
  int J3start = inData.indexOf('C');
  int J4start = inData.indexOf('D');
  int J5start = inData.indexOf('E');
  int J6start = inData.indexOf('F');
  int WristConStart = inData.indexOf('W');
  JangleIn[0] = inData.substring(J1start + 1, J2start).toFloat();
  JangleIn[1] = inData.substring(J2start + 1, J3start).toFloat();
  JangleIn[2] = inData.substring(J3start + 1, J4start).toFloat();
  JangleIn[3] = inData.substring(J4start + 1, J5start).toFloat();
  JangleIn[4] = inData.substring(J5start + 1, J6start).toFloat();
  JangleIn[5] = inData.substring(J6start + 1, WristConStart).toFloat();
  WristCon = inData.substring(WristConStart + 1);
  WristCon.trim();

  SolveInverseKinematics();

  String echo = "";
  delay(5);
  Serial.println(inData);
}

// LL - homing (drive each joint to its limit switch and back off to set the reference)
void cmd_homing() {
  int J1start = inData.indexOf('A');
  int J2start = inData.indexOf('B');
  int J3start = inData.indexOf('C');
  int J4start = inData.indexOf('D');
  int J5start = inData.indexOf('E');
  int J6start = inData.indexOf('F');
  int J7start = inData.indexOf('G');
  int J8start = inData.indexOf('H');
  int J9start = inData.indexOf('I');

  int J1calstart = inData.indexOf('J');
  int J2calstart = inData.indexOf('K');
  int J3calstart = inData.indexOf('L');
  int J4calstart = inData.indexOf('M');
  int J5calstart = inData.indexOf('N');
  int J6calstart = inData.indexOf('O');
  int J7calstart = inData.indexOf('P');
  int J8calstart = inData.indexOf('Q');
  int J9calstart = inData.indexOf('R');



  ///
  int J1req = inData.substring(J1start + 1, J2start).toInt();
  int J2req = inData.substring(J2start + 1, J3start).toInt();
  int J3req = inData.substring(J3start + 1, J4start).toInt();
  int J4req = inData.substring(J4start + 1, J5start).toInt();
  int J5req = inData.substring(J5start + 1, J6start).toInt();
  int J6req = inData.substring(J6start + 1, J7start).toInt();
  int J7req = inData.substring(J7start + 1, J8start).toInt();
  int J8req = inData.substring(J8start + 1, J9start).toInt();
  int J9req = inData.substring(J9start + 1, J1calstart).toInt();



  float J1calOff = inData.substring(J1calstart + 1, J2calstart).toFloat();
  float J2calOff = inData.substring(J2calstart + 1, J3calstart).toFloat();
  float J3calOff = inData.substring(J3calstart + 1, J4calstart).toFloat();
  float J4calOff = inData.substring(J4calstart + 1, J5calstart).toFloat();
  float J5calOff = inData.substring(J5calstart + 1, J6calstart).toFloat();
  float J6calOff = inData.substring(J6calstart + 1, J7calstart).toFloat();
  float J7calOff = inData.substring(J7calstart + 1, J8calstart).toFloat();
  float J8calOff = inData.substring(J8calstart + 1, J9calstart).toFloat();
  float J9calOff = inData.substring(J9calstart + 1).toFloat();
  ///
  float SpeedIn;
  ///
  int J1Step = 0;
  int J2Step = 0;
  int J3Step = 0;
  int J4Step = 0;
  int J5Step = 0;
  int J6Step = 0;
  int J7Step = 0;
  int J8Step = 0;
  int J9Step = 0;
  ///
  int J1stepCen = 0;
  int J2stepCen = 0;
  int J3stepCen = 0;
  int J4stepCen = 0;
  int J5stepCen = 0;
  int J5step90 = 0;
  int J6stepCen = 0;
  int J7stepCen = 0;
  int J8stepCen = 0;
  int J9stepCen = 0;
  ///
  int J1dir = 1;
  int J2dir = 1;
  int J3dir = 1;
  int J4dir = 1;
  int J5dir = 1;
  int J6dir = 1;
  int J7dir = 1;
  int J8dir = 1;
  int J9dir = 1;

  int Jreq[9] = { J1req, J2req, J3req, J4req, J5req, J6req, J7req, J8req, J9req };
  int JStepLim[9] = { jointStepLim[0], jointStepLim[1], jointStepLim[2], jointStepLim[3], jointStepLim[4], jointStepLim[5], jointStepLim[6], jointStepLim[7], jointStepLim[8] };
  int JStep[9] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };

  for (int i = 0; i < 9; i++) {
    if (Jreq[i] == 1) {
      JStep[i] = JStepLim[i];
    }
  }

  //--CALL FUNCT TO DRIVE TO LIMITS--
  SpeedIn = 40;
  driveLimit(JStep, SpeedIn);




  // set master steps and center step (original behavior):
  // after homing, re-reference to configured axis origin then move to defined home/center.
  if (J1req == 1) {
    if (jointCalDir[0] == 1) {
      jointStepM[0] = ((jointAxisLim[0]) + jointCalBaseOff[0] + J1calOff) * jointStepDeg[0];
      J1stepCen = ((jointAxisLimPos[0]) + jointCalBaseOff[0] + J1calOff) * jointStepDeg[0];
    } else {
      jointStepM[0] = (0 + jointCalBaseOff[0] + J1calOff) * jointStepDeg[0];
      J1stepCen = ((jointAxisLimNeg[0]) - jointCalBaseOff[0] - J1calOff) * jointStepDeg[0];
    }
  }
  if (J2req == 1) {
    if (jointCalDir[1] == 1) {
      jointStepM[1] = ((jointAxisLim[1]) + jointCalBaseOff[1] + J2calOff) * jointStepDeg[1];
      J2stepCen = ((jointAxisLimPos[1]) + jointCalBaseOff[1] + J2calOff) * jointStepDeg[1];
    } else {
      jointStepM[1] = (0 + jointCalBaseOff[1] + J2calOff) * jointStepDeg[1];
      J2stepCen = ((jointAxisLimNeg[1]) - jointCalBaseOff[1] - J2calOff) * jointStepDeg[1];
    }
  }
  if (J3req == 1) {
    if (jointCalDir[2] == 1) {
      jointStepM[2] = ((jointAxisLim[2]) + jointCalBaseOff[2] + J3calOff) * jointStepDeg[2];
      J3stepCen = ((jointAxisLimPos[2]) + jointCalBaseOff[2] + J3calOff) * jointStepDeg[2];
    } else {
      jointStepM[2] = (0 + jointCalBaseOff[2] + J3calOff) * jointStepDeg[2];
      J3stepCen = ((jointAxisLimNeg[2]) - jointCalBaseOff[2] - J3calOff) * jointStepDeg[2];
    }
  }
  if (J4req == 1) {
    if (jointCalDir[3] == 1) {
      jointStepM[3] = ((jointAxisLim[3]) + jointCalBaseOff[3] + J4calOff) * jointStepDeg[3];
      J4stepCen = ((jointAxisLimPos[3]) + jointCalBaseOff[3] + J4calOff) * jointStepDeg[3];
    } else {
      jointStepM[3] = (0 + jointCalBaseOff[3] + J4calOff) * jointStepDeg[3];
      J4stepCen = ((jointAxisLimNeg[3]) - jointCalBaseOff[3] - J4calOff) * jointStepDeg[3];
    }
  }
  if (J5req == 1) {
    if (jointCalDir[4] == 1) {
      jointStepM[4] = ((jointAxisLim[4]) + jointCalBaseOff[4] + J5calOff) * jointStepDeg[4];
      J5stepCen = ((jointAxisLimPos[4]) + jointCalBaseOff[4] + J5calOff) * jointStepDeg[4];
      J5step90 = (((jointAxisLimNeg[4]) + jointCalBaseOff[4] + J5calOff) - 90) * jointStepDeg[4];
    } else {
      jointStepM[4] = (0 + jointCalBaseOff[4] + J5calOff) * jointStepDeg[4];
      J5stepCen = ((jointAxisLimNeg[4]) - jointCalBaseOff[4] - J5calOff) * jointStepDeg[4];
      J5step90 = (((jointAxisLimNeg[4]) - jointCalBaseOff[4] - J5calOff) + 90) * jointStepDeg[4];
    }
  }
  if (J6req == 1) {
    if (jointCalDir[5] == 1) {
      jointStepM[5] = ((jointAxisLim[5]) + jointCalBaseOff[5] + J6calOff) * jointStepDeg[5];
      J6stepCen = ((jointAxisLimPos[5]) + jointCalBaseOff[5] + J6calOff) * jointStepDeg[5];
    } else {
      jointStepM[5] = (0 + jointCalBaseOff[5] + J6calOff) * jointStepDeg[5];
      J6stepCen = ((jointAxisLimNeg[5]) - jointCalBaseOff[5] - J6calOff) * jointStepDeg[5];
    }
  }
  if (J7req == 1) {
    if (jointCalDir[6] == 1) {
      jointStepM[6] = ((jointAxisLim[6]) + jointCalBaseOff[6] + J7calOff) * jointStepDeg[6];
      J7stepCen = ((jointAxisLimPos[6]) + jointCalBaseOff[6] + J7calOff) * jointStepDeg[6];
    } else {
      jointStepM[6] = (0 + jointCalBaseOff[6] + J7calOff) * jointStepDeg[6];
      J7stepCen = ((jointAxisLimNeg[6]) - jointCalBaseOff[6] - J7calOff) * jointStepDeg[6];
    }
  }
  if (J8req == 1) {
    if (jointCalDir[7] == 1) {
      jointStepM[7] = ((jointAxisLim[7]) + jointCalBaseOff[7] + J8calOff) * jointStepDeg[7];
      J8stepCen = ((jointAxisLimPos[7]) + jointCalBaseOff[7] + J8calOff) * jointStepDeg[7];
    } else {
      jointStepM[7] = (0 + jointCalBaseOff[7] + J8calOff) * jointStepDeg[7];
      J8stepCen = ((jointAxisLimNeg[7]) - jointCalBaseOff[7] - J8calOff) * jointStepDeg[7];
    }
  }
  if (J9req == 1) {
    if (jointCalDir[8] == 1) {
      jointStepM[8] = ((jointAxisLim[8]) + jointCalBaseOff[8] + J9calOff) * jointStepDeg[8];
      J9stepCen = ((jointAxisLimPos[8]) + jointCalBaseOff[8] + J9calOff) * jointStepDeg[8];
    } else {
      jointStepM[8] = (0 + jointCalBaseOff[8] + J9calOff) * jointStepDeg[8];
      J9stepCen = ((jointAxisLimNeg[8]) - jointCalBaseOff[8] - J9calOff) * jointStepDeg[8];
    }
  }

  // move to center
  if (jointCalDir[0]) {
    J1dir = 0;
  } else {
    J1dir = 1;
  }
  if (jointCalDir[1]) {
    J2dir = 0;
  } else {
    J2dir = 1;
  }
  if (jointCalDir[2]) {
    J3dir = 0;
  } else {
    J3dir = 1;
  }
  if (jointCalDir[3]) {
    J4dir = 0;
  } else {
    J4dir = 1;
  }
  if (jointCalDir[4]) {
    J5dir = 0;
  } else {
    J5dir = 1;
  }
  if (jointCalDir[5]) {
    J6dir = 0;
  } else {
    J6dir = 1;
  }
  if (jointCalDir[6]) {
    J7dir = 0;
  } else {
    J7dir = 1;
  }
  if (jointCalDir[7]) {
    J8dir = 0;
  } else {
    J8dir = 1;
  }
  if (jointCalDir[8]) {
    J9dir = 0;
  } else {
    J9dir = 1;
  }

  float ACCspd = 10;
  float DCCspd = 10;
  String SpeedType = "p";
  float SpeedVal = 50;
  float ACCramp = 50;

  // Keep encoder feedback aligned with the post-homing step reference.
  resetEncoders();
  driveMotorsJ(J1stepCen, J2stepCen, J3stepCen, J4stepCen, J5step90, J6stepCen, J7stepCen, J8stepCen, J9stepCen, J1dir, J2dir, J3dir, J4dir, J5dir, J6dir, J7dir, J8dir, J9dir, SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
  sendRobotPos();
  inData = "";  // Clear recieved buffer
}

// LC - liveCartesianJog
void cmd_liveCartesianJog() {
  delay(5);
  Serial.println();


  updatePos();

  int dir[9], stepDif[9], axisFault[9] = { 0 };
  int TotalAxisFault = 0;

  bool JogInPoc = true;
  Alarm = "0";


  int VStart = inData.indexOf("V");
  int SPstart = inData.indexOf("S");
  int AcStart = inData.indexOf("Ac");
  int DcStart = inData.indexOf("Dc");
  int RmStart = inData.indexOf("Rm");
  int WristConStart = inData.indexOf("W");
  int LoopModeStart = inData.indexOf("Lm");


  float Vector = inData.substring(VStart + 1, SPstart).toFloat();
  String SpeedType = inData.substring(SPstart + 1, SPstart + 2);
  float SpeedVal = inData.substring(SPstart + 2, AcStart).toFloat();
  float ACCspd = 0;
  float DCCspd = 0;
  float ACCramp = 10;
  WristCon = inData.substring(WristConStart + 1, LoopModeStart);
  String LoopMode = inData.substring(LoopModeStart + 2);
  parseLoopMode(LoopMode);

  inData = "";  // Clear recieved buffer

  xyzuvw_In[0] = xyzuvw_Out[0];
  xyzuvw_In[1] = xyzuvw_Out[1];
  xyzuvw_In[2] = xyzuvw_Out[2];
  xyzuvw_In[3] = xyzuvw_Out[3];
  xyzuvw_In[4] = xyzuvw_Out[4];
  xyzuvw_In[5] = xyzuvw_Out[5];


  while (JogInPoc == true) {

    if (Vector == 10) {
      xyzuvw_In[0] = xyzuvw_Out[0] - JogStepInc;
    }
    if (Vector == 11) {
      xyzuvw_In[0] = xyzuvw_Out[0] + JogStepInc;
    }

    if (Vector == 20) {
      xyzuvw_In[1] = xyzuvw_Out[1] - JogStepInc;
    }
    if (Vector == 21) {
      xyzuvw_In[1] = xyzuvw_Out[1] + JogStepInc;
    }

    if (Vector == 30) {
      xyzuvw_In[2] = xyzuvw_Out[2] - JogStepInc;
    }
    if (Vector == 31) {
      xyzuvw_In[2] = xyzuvw_Out[2] + JogStepInc;
    }

    if (Vector == 40) {
      xyzuvw_In[3] = xyzuvw_Out[3] - JogStepInc;
    }
    if (Vector == 41) {
      xyzuvw_In[3] = xyzuvw_Out[3] + JogStepInc;
    }

    if (Vector == 50) {
      xyzuvw_In[4] = xyzuvw_Out[4] - JogStepInc;
    }
    if (Vector == 51) {
      xyzuvw_In[4] = xyzuvw_Out[4] + JogStepInc;
    }

    if (Vector == 60) {
      xyzuvw_In[5] = xyzuvw_Out[5] - JogStepInc;
    }
    if (Vector == 61) {
      xyzuvw_In[5] = xyzuvw_Out[5] + JogStepInc;
    }

    SolveInverseKinematics();

    //plan the move (arm only; external axes stay put)
    float angle[6] = { JangleOut[0], JangleOut[1], JangleOut[2], JangleOut[3], JangleOut[4], JangleOut[5] };
    TotalAxisFault = planArmMove(angle, stepDif, dir, axisFault);

    //send move command if no axis limit error
    if (TotalAxisFault == 0 && KinematicError == 0) {
      driveMotorsJ(abs(stepDif[0]), abs(stepDif[1]), abs(stepDif[2]), abs(stepDif[3]), abs(stepDif[4]), abs(stepDif[5]), abs(stepDif[6]), abs(stepDif[7]), abs(stepDif[8]), dir[0], dir[1], dir[2], dir[3], dir[4], dir[5], dir[6], dir[7], dir[8], SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
      updatePos();
    }

    //stop loop if any serial command is recieved - but the expected command is "S" to stop the loop.

    char recieved = Serial.read();
    inData += recieved;
    if (recieved == '\n') {
      break;
    }

    //end loop
  }

  TotalCollision = jointCollision[0] + jointCollision[1] + jointCollision[2] + jointCollision[3] + jointCollision[4] + jointCollision[5];
  if (TotalCollision > 0) {
    flag = "EC" + String(jointCollision[0]) + String(jointCollision[1]) + String(jointCollision[2]) + String(jointCollision[3]) + String(jointCollision[4]) + String(jointCollision[5]);
  }

  //send move command if no axis limit error
  if (TotalAxisFault == 0 && KinematicError == 0) {
    sendRobotPos();
  } else if (KinematicError == 1) {
    Alarm = "ER";
    delay(5);
    Serial.println(Alarm);
    Alarm = "0";
  } else {
    Alarm = "EL" + String(axisFault[0]) + String(axisFault[1]) + String(axisFault[2]) + String(axisFault[3]) + String(axisFault[4]) + String(axisFault[5]);
    delay(5);
    Serial.println(Alarm);
    Alarm = "0";
  }

  inData = "";  // Clear recieved buffer
  ////////MOVE COMPLETE///////////
}

// LJ - liveJointJog
void cmd_liveJointJog() {

  int dir[9], stepDif[9], axisFault[9] = { 0 };
  int TotalAxisFault = 0;

  bool JogInPoc = true;
  Alarm = "0";


  int VStart = inData.indexOf("V");
  int SPstart = inData.indexOf("S");
  int AcStart = inData.indexOf("Ac");
  int DcStart = inData.indexOf("Dc");
  int RmStart = inData.indexOf("Rm");
  int WristConStart = inData.indexOf("W");
  int LoopModeStart = inData.indexOf("Lm");


  float Vector = inData.substring(VStart + 1, SPstart).toFloat();
  String SpeedType = inData.substring(SPstart + 1, SPstart + 2);
  float SpeedVal = inData.substring(SPstart + 2, AcStart).toFloat();
  float ACCspd = 0;
  float DCCspd = 0;
  float ACCramp = 10;
  WristCon = inData.substring(WristConStart + 1, LoopModeStart);
  String LoopMode = inData.substring(LoopModeStart + 2);
  parseLoopMode(LoopMode);

  inData = "";  // Clear recieved buffer

  //clear serial
  delay(5);
  Serial.println();
  updatePos();

  float J1Angle = JangleIn[0];
  float J2Angle = JangleIn[1];
  float J3Angle = JangleIn[2];
  float J4Angle = JangleIn[3];
  float J5Angle = JangleIn[4];
  float J6Angle = JangleIn[5];
  float J7Angle = J7_pos;
  float J8Angle = J8_pos;
  float J9Angle = J9_pos;

  while (JogInPoc == true) {

    if (Vector == 10) {
      J1Angle = JangleIn[0] - .25;
    }
    if (Vector == 11) {
      J1Angle = JangleIn[0] + .25;
    }

    if (Vector == 20) {
      J2Angle = JangleIn[1] - .25;
    }
    if (Vector == 21) {
      J2Angle = JangleIn[1] + .25;
    }

    if (Vector == 30) {
      J3Angle = JangleIn[2] - .25;
    }
    if (Vector == 31) {
      J3Angle = JangleIn[2] + .25;
    }

    if (Vector == 40) {
      J4Angle = JangleIn[3] - .25;
    }
    if (Vector == 41) {
      J4Angle = JangleIn[3] + .25;
    }

    if (Vector == 50) {
      J5Angle = JangleIn[4] - .25;
    }
    if (Vector == 51) {
      J5Angle = JangleIn[4] + .25;
    }

    if (Vector == 60) {
      J6Angle = JangleIn[5] - .25;
    }
    if (Vector == 61) {
      J6Angle = JangleIn[5] + .25;
    }
    if (Vector == 70) {
      J7Angle = J7_pos - .25;
    }
    if (Vector == 71) {
      J7Angle = J7_pos + .25;
    }
    if (Vector == 80) {
      J8Angle = J8_pos - .25;
    }
    if (Vector == 81) {
      J8Angle = J8_pos + .25;
    }
    if (Vector == 90) {
      J9Angle = J9_pos - .25;
    }
    if (Vector == 91) {
      J9Angle = J9_pos + .25;
    }

    //plan the move from the current jog target angles
    float angle[9] = { J1Angle, J2Angle, J3Angle, J4Angle, J5Angle, J6Angle, J7Angle, J8Angle, J9Angle };
    TotalAxisFault = planJointMove(angle, stepDif, dir, axisFault);

    //send move command if no axis limit error
    if (TotalAxisFault == 0 && KinematicError == 0) {
      driveMotorsJ(abs(stepDif[0]), abs(stepDif[1]), abs(stepDif[2]), abs(stepDif[3]), abs(stepDif[4]), abs(stepDif[5]), abs(stepDif[6]), abs(stepDif[7]), abs(stepDif[8]), dir[0], dir[1], dir[2], dir[3], dir[4], dir[5], dir[6], dir[7], dir[8], SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
      updatePos();
    }

    //stop loop if any serial command is recieved - but the expected command is "S" to stop the loop.

    char recieved = Serial.read();
    inData += recieved;
    if (recieved == '\n') {
      break;
    }

    //end loop
  }

  TotalCollision = jointCollision[0] + jointCollision[1] + jointCollision[2] + jointCollision[3] + jointCollision[4] + jointCollision[5];
  if (TotalCollision > 0) {
    flag = "EC" + String(jointCollision[0]) + String(jointCollision[1]) + String(jointCollision[2]) + String(jointCollision[3]) + String(jointCollision[4]) + String(jointCollision[5]);
  }

  //send move command if no axis limit error
  if (TotalAxisFault == 0 && KinematicError == 0) {
    sendRobotPos();
  } else if (KinematicError == 1) {
    Alarm = "ER";
    delay(5);
    Serial.println(Alarm);
    Alarm = "0";
  } else {
    Alarm = "EL" + String(axisFault[0]) + String(axisFault[1]) + String(axisFault[2]) + String(axisFault[3]) + String(axisFault[4]) + String(axisFault[5]) + String(axisFault[6]) + String(axisFault[7]) + String(axisFault[8]);
    delay(5);
    Serial.println(Alarm);
    Alarm = "0";
  }

  inData = "";  // Clear recieved buffer
  ////////MOVE COMPLETE///////////
}

// LT - liveToolJog
void cmd_liveToolJog() {
  delay(5);
  Serial.println();

  updatePos();

  int dir[9], stepDif[9], axisFault[9] = { 0 };
  int TotalAxisFault = 0;

  float Xtool = Robot_Kin_Tool[0];
  float Ytool = Robot_Kin_Tool[1];
  float Ztool = Robot_Kin_Tool[2];
  float RZtool = Robot_Kin_Tool[3];
  float RYtool = Robot_Kin_Tool[4];
  float RXtool = Robot_Kin_Tool[5];

  bool JogInPoc = true;
  Alarm = "0";

  int VStart = inData.indexOf("V");
  int SPstart = inData.indexOf("S");
  int AcStart = inData.indexOf("Ac");
  int DcStart = inData.indexOf("Dc");
  int RmStart = inData.indexOf("Rm");
  int WristConStart = inData.indexOf("W");
  int LoopModeStart = inData.indexOf("Lm");

  float Vector = inData.substring(VStart + 1, SPstart).toFloat();
  String SpeedType = inData.substring(SPstart + 1, SPstart + 2);
  float SpeedVal = inData.substring(SPstart + 2, AcStart).toFloat();
  float ACCspd = 100;
  float DCCspd = 100;
  float ACCramp = 100;
  WristCon = inData.substring(WristConStart + 1, LoopModeStart);
  String LoopMode = inData.substring(LoopModeStart + 2);
  parseLoopMode(LoopMode);

  inData = "";  // Clear recieved buffer


  Xtool = Robot_Kin_Tool[0];
  Ytool = Robot_Kin_Tool[1];
  Ztool = Robot_Kin_Tool[2];
  RXtool = Robot_Kin_Tool[3];
  RYtool = Robot_Kin_Tool[4];
  RZtool = Robot_Kin_Tool[5];

  JangleIn[0] = (jointStepM[0] - jointZeroStep[0]) / jointStepDeg[0];
  JangleIn[1] = (jointStepM[1] - jointZeroStep[1]) / jointStepDeg[1];
  JangleIn[2] = (jointStepM[2] - jointZeroStep[2]) / jointStepDeg[2];
  JangleIn[3] = (jointStepM[3] - jointZeroStep[3]) / jointStepDeg[3];
  JangleIn[4] = (jointStepM[4] - jointZeroStep[4]) / jointStepDeg[4];
  JangleIn[5] = (jointStepM[5] - jointZeroStep[5]) / jointStepDeg[5];

  while (JogInPoc == true) {

    if (Vector == 10) {
      Robot_Kin_Tool[0] = Robot_Kin_Tool[0] - 1;
    }
    if (Vector == 11) {
      Robot_Kin_Tool[0] = Robot_Kin_Tool[0] + 1;
    }

    if (Vector == 20) {
      Robot_Kin_Tool[1] = Robot_Kin_Tool[1] - 1;
    }
    if (Vector == 21) {
      Robot_Kin_Tool[1] = Robot_Kin_Tool[1] + 1;
    }

    if (Vector == 30) {
      Robot_Kin_Tool[2] = Robot_Kin_Tool[2] - 1;
    }
    if (Vector == 31) {
      Robot_Kin_Tool[2] = Robot_Kin_Tool[2] + 1;
    }

    if (Vector == 60) {
      Robot_Kin_Tool[3] = Robot_Kin_Tool[3] - 1 * M_PI / 180;
    }
    if (Vector == 61) {
      Robot_Kin_Tool[3] = Robot_Kin_Tool[3] + 1 * M_PI / 180;
    }

    if (Vector == 50) {
      Robot_Kin_Tool[4] = Robot_Kin_Tool[4] - 1 * M_PI / 180;
    }
    if (Vector == 51) {
      Robot_Kin_Tool[4] = Robot_Kin_Tool[4] + 1 * M_PI / 180;
    }

    if (Vector == 40) {
      Robot_Kin_Tool[5] = Robot_Kin_Tool[5] - 1 * M_PI / 180;
    }
    if (Vector == 41) {
      Robot_Kin_Tool[5] = Robot_Kin_Tool[5] + 1 * M_PI / 180;
    }



    xyzuvw_In[0] = xyzuvw_Out[0];
    xyzuvw_In[1] = xyzuvw_Out[1];
    xyzuvw_In[2] = xyzuvw_Out[2];
    xyzuvw_In[3] = xyzuvw_Out[3];
    xyzuvw_In[4] = xyzuvw_Out[4];
    xyzuvw_In[5] = xyzuvw_Out[5];

    SolveInverseKinematics();

    Robot_Kin_Tool[0] = Xtool;
    Robot_Kin_Tool[1] = Ytool;
    Robot_Kin_Tool[2] = Ztool;
    Robot_Kin_Tool[3] = RXtool;
    Robot_Kin_Tool[4] = RYtool;
    Robot_Kin_Tool[5] = RZtool;

    //plan the move (arm only; external axes stay put)
    float angle[6] = { JangleOut[0], JangleOut[1], JangleOut[2], JangleOut[3], JangleOut[4], JangleOut[5] };
    TotalAxisFault = planArmMove(angle, stepDif, dir, axisFault);

    //send move command if no axis limit error
    if (TotalAxisFault == 0 && KinematicError == 0) {
      driveMotorsJ(abs(stepDif[0]), abs(stepDif[1]), abs(stepDif[2]), abs(stepDif[3]), abs(stepDif[4]), abs(stepDif[5]), abs(stepDif[6]), abs(stepDif[7]), abs(stepDif[8]), dir[0], dir[1], dir[2], dir[3], dir[4], dir[5], dir[6], dir[7], dir[8], SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
      updatePos();
    }

    //stop loop if any serial command is recieved - but the expected command is "S" to stop the loop.

    char recieved = Serial.read();
    inData += recieved;
    if (recieved == '\n') {
      break;
    }

    //end loop
  }

  TotalCollision = jointCollision[0] + jointCollision[1] + jointCollision[2] + jointCollision[3] + jointCollision[4] + jointCollision[5];
  if (TotalCollision > 0) {
    flag = "EC" + String(jointCollision[0]) + String(jointCollision[1]) + String(jointCollision[2]) + String(jointCollision[3]) + String(jointCollision[4]) + String(jointCollision[5]);
  }

  //send move command if no axis limit error
  if (TotalAxisFault == 0 && KinematicError == 0) {
    sendRobotPos();
  } else if (KinematicError == 1) {
    Alarm = "ER";
    delay(5);
    Serial.println(Alarm);
    Alarm = "0";
  } else {
    Alarm = "EL" + String(axisFault[0]) + String(axisFault[1]) + String(axisFault[2]) + String(axisFault[3]) + String(axisFault[4]) + String(axisFault[5]);
    delay(5);
    Serial.println(Alarm);
    Alarm = "0";
  }

  inData = "";  // Clear recieved buffer
  ////////MOVE COMPLETE///////////
}

// JT - jogTool
void cmd_jogTool() {
  int dir[9], stepDif[9], axisFault[9] = { 0 };
  int TotalAxisFault = 0;

  float Xtool = Robot_Kin_Tool[0];
  float Ytool = Robot_Kin_Tool[1];
  float Ztool = Robot_Kin_Tool[2];
  float RZtool = Robot_Kin_Tool[3];
  float RYtool = Robot_Kin_Tool[4];
  float RXtool = Robot_Kin_Tool[5];

  String Alarm = "0";

  int SPstart = inData.indexOf('S');
  int AcStart = inData.indexOf('G');
  int DcStart = inData.indexOf('H');
  int RmStart = inData.indexOf('I');
  int LoopModeStart = inData.indexOf("Lm");

  String Dir = inData.substring(0, 2);  // this should be Z0 or Z1
  float Dist = inData.substring(2, SPstart).toFloat();
  String SpeedType = inData.substring(SPstart + 1, SPstart + 2);
  float SpeedVal = inData.substring(SPstart + 2, AcStart).toFloat();
  float ACCspd = inData.substring(AcStart + 1, DcStart).toInt();
  float DCCspd = inData.substring(DcStart + 1, RmStart).toInt();
  float ACCramp = inData.substring(RmStart + 1, LoopModeStart).toInt();
  String LoopMode = inData.substring(LoopModeStart + 2);
  parseLoopMode(LoopMode);

  if (Dir == "X0") {
    Robot_Kin_Tool[0] = Robot_Kin_Tool[0] + Dist;
  } else if (Dir == "X1") {
    Robot_Kin_Tool[0] = Robot_Kin_Tool[0] - Dist;
  } else if (Dir == "Y0") {
    Robot_Kin_Tool[1] = Robot_Kin_Tool[1] + Dist;
  } else if (Dir == "Y1") {
    Robot_Kin_Tool[1] = Robot_Kin_Tool[1] - Dist;
  } else if (Dir == "Z0") {
    Robot_Kin_Tool[2] = Robot_Kin_Tool[2] + Dist;
  } else if (Dir == "Z1") {
    Robot_Kin_Tool[2] = Robot_Kin_Tool[2] - Dist;
  } else if (Dir == "R0") {
    Robot_Kin_Tool[5] = Robot_Kin_Tool[5] + Dist * M_PI / 180;
  } else if (Dir == "R1") {
    Robot_Kin_Tool[5] = Robot_Kin_Tool[5] - Dist * M_PI / 180;
  } else if (Dir == "P0") {
    Robot_Kin_Tool[4] = Robot_Kin_Tool[4] + Dist * M_PI / 180;
  } else if (Dir == "P1") {
    Robot_Kin_Tool[4] = Robot_Kin_Tool[4] - Dist * M_PI / 180;
  } else if (Dir == "W0") {
    Robot_Kin_Tool[3] = Robot_Kin_Tool[3] + Dist * M_PI / 180;
  } else if (Dir == "W1") {
    Robot_Kin_Tool[3] = Robot_Kin_Tool[3] - Dist * M_PI / 180;
  }


  JangleIn[0] = (jointStepM[0] - jointZeroStep[0]) / jointStepDeg[0];
  JangleIn[1] = (jointStepM[1] - jointZeroStep[1]) / jointStepDeg[1];
  JangleIn[2] = (jointStepM[2] - jointZeroStep[2]) / jointStepDeg[2];
  JangleIn[3] = (jointStepM[3] - jointZeroStep[3]) / jointStepDeg[3];
  JangleIn[4] = (jointStepM[4] - jointZeroStep[4]) / jointStepDeg[4];
  JangleIn[5] = (jointStepM[5] - jointZeroStep[5]) / jointStepDeg[5];


  xyzuvw_In[0] = xyzuvw_Out[0];
  xyzuvw_In[1] = xyzuvw_Out[1];
  xyzuvw_In[2] = xyzuvw_Out[2];
  xyzuvw_In[3] = xyzuvw_Out[3];
  xyzuvw_In[4] = xyzuvw_Out[4];
  xyzuvw_In[5] = xyzuvw_Out[5];

  SolveInverseKinematics();

  Robot_Kin_Tool[0] = Xtool;
  Robot_Kin_Tool[1] = Ytool;
  Robot_Kin_Tool[2] = Ztool;
  Robot_Kin_Tool[3] = RZtool;
  Robot_Kin_Tool[4] = RYtool;
  Robot_Kin_Tool[5] = RXtool;


  // plan the move (arm only; external axes stay put)
  float angle[6] = { JangleOut[0], JangleOut[1], JangleOut[2], JangleOut[3], JangleOut[4], JangleOut[5] };
  TotalAxisFault = planArmMove(angle, stepDif, dir, axisFault);

  debug = String(SpeedVal);
  //send move command if no axis limit error
  if (TotalAxisFault == 0 && KinematicError == 0) {
    resetEncoders();
    driveMotorsJ(abs(stepDif[0]), abs(stepDif[1]), abs(stepDif[2]), abs(stepDif[3]), abs(stepDif[4]), abs(stepDif[5]), abs(stepDif[6]), abs(stepDif[7]), abs(stepDif[8]), dir[0], dir[1], dir[2], dir[3], dir[4], dir[5], dir[6], dir[7], dir[8], SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
    checkEncoders();
    sendRobotPos();
  } else if (KinematicError == 1) {
    Alarm = "ER";
    delay(5);
    Serial.println(Alarm);
    Alarm = "0";
  } else {
    Alarm = "EL" + String(axisFault[0]) + String(axisFault[1]) + String(axisFault[2]) + String(axisFault[3]) + String(axisFault[4]) + String(axisFault[5]);
    delay(5);
    Serial.println(Alarm);
    Alarm = "0";
  }

  inData = "";  // Clear recieved buffer
  ////////MOVE COMPLETE///////////
}

// MV - moveVision
void cmd_moveVision() {
  int dir[9], stepDif[9], axisFault[9];
  int TotalAxisFault = 0;

  int xStart = inData.indexOf("X");
  int yStart = inData.indexOf("Y");
  int zStart = inData.indexOf("Z");
  int rzStart = inData.indexOf("Rz");
  int ryStart = inData.indexOf("Ry");
  int rxStart = inData.indexOf("Rx");
  int J7Start = inData.indexOf("J7");
  int J8Start = inData.indexOf("J8");
  int J9Start = inData.indexOf("J9");
  int SPstart = inData.indexOf("S");
  int AcStart = inData.indexOf("Ac");
  int DcStart = inData.indexOf("Dc");
  int RmStart = inData.indexOf("Rm");
  int RndStart = inData.indexOf("Rnd");
  int WristConStart = inData.indexOf("W");
  int VisRotStart = inData.indexOf("Vr");
  int LoopModeStart = inData.indexOf("Lm");

  xyzuvw_In[0] = inData.substring(xStart + 1, yStart).toFloat();
  xyzuvw_In[1] = inData.substring(yStart + 1, zStart).toFloat();
  xyzuvw_In[2] = inData.substring(zStart + 1, rzStart).toFloat();
  xyzuvw_In[3] = inData.substring(rzStart + 2, ryStart).toFloat();
  xyzuvw_In[4] = inData.substring(ryStart + 2, rxStart).toFloat();
  xyzuvw_In[5] = inData.substring(rxStart + 2, J7Start).toFloat();
  J7_In = inData.substring(J7Start + 2, J8Start).toFloat();
  J8_In = inData.substring(J8Start + 2, J9Start).toFloat();
  J9_In = inData.substring(J9Start + 2, SPstart).toFloat();

  String SpeedType = inData.substring(SPstart + 1, SPstart + 2);
  float SpeedVal = inData.substring(SPstart + 2, AcStart).toFloat();
  float ACCspd = inData.substring(AcStart + 2, DcStart).toFloat();
  float DCCspd = inData.substring(DcStart + 2, RmStart).toFloat();
  float ACCramp = inData.substring(RmStart + 2, RndStart).toFloat();
  float Rounding = inData.substring(RndStart + 3, WristConStart).toFloat();
  WristCon = inData.substring(WristConStart + 1, VisRotStart);
  float VisRot = inData.substring(VisRotStart + 2, LoopModeStart).toFloat();
  String LoopMode = inData.substring(LoopModeStart + 2);
  parseLoopMode(LoopMode);

  //get current tool rotation
  float RXtool = Robot_Kin_Tool[5];


  // offset tool rotation by the found vision angle
  Robot_Kin_Tool[5] = Robot_Kin_Tool[5] - VisRot * M_PI / 180;

  //solve kinematics
  SolveInverseKinematics();

  // restore tool rotation (JangleOut is already computed by the IK above)
  Robot_Kin_Tool[5] = RXtool;

  // plan the move from the IK result (arm) plus the external-axis targets
  float angle[9] = { JangleOut[0], JangleOut[1], JangleOut[2], JangleOut[3], JangleOut[4],
                     JangleOut[5], J7_In, J8_In, J9_In };
  TotalAxisFault = planJointMove(angle, stepDif, dir, axisFault);

  //send move command if no axis limit error
  if (TotalAxisFault == 0 && KinematicError == 0) {
    resetEncoders();
    driveMotorsJ(abs(stepDif[0]), abs(stepDif[1]), abs(stepDif[2]), abs(stepDif[3]), abs(stepDif[4]), abs(stepDif[5]), abs(stepDif[6]), abs(stepDif[7]), abs(stepDif[8]), dir[0], dir[1], dir[2], dir[3], dir[4], dir[5], dir[6], dir[7], dir[8], SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
    checkEncoders();
    sendRobotPos();
  } else if (KinematicError == 1) {
    Alarm = "ER";
    delay(5);
    Serial.println(Alarm);
    Alarm = "0";
  } else {
    Alarm = "EL" + String(axisFault[0]) + String(axisFault[1]) + String(axisFault[2]) + String(axisFault[3]) + String(axisFault[4]) + String(axisFault[5]) + String(axisFault[6]) + String(axisFault[7]) + String(axisFault[8]);
    delay(5);
    Serial.println(Alarm);
    Alarm = "0";
  }



  inData = "";  // Clear recieved buffer
  ////////MOVE COMPLETE///////////
}

// RJ - moveJointsRotation
void cmd_moveJointsRotation() {
  int dir[9], stepDif[9], axisFault[9];
  int TotalAxisFault = 0;

  int J1stepStart = inData.indexOf("A");
  int J2stepStart = inData.indexOf("B");
  int J3stepStart = inData.indexOf("C");
  int J4stepStart = inData.indexOf("D");
  int J5stepStart = inData.indexOf("E");
  int J6stepStart = inData.indexOf("F");
  int J7Start = inData.indexOf("J7");
  int J8Start = inData.indexOf("J8");
  int J9Start = inData.indexOf("J9");
  int SPstart = inData.indexOf("S");
  int AcStart = inData.indexOf("Ac");
  int DcStart = inData.indexOf("Dc");
  int RmStart = inData.indexOf("Rm");
  int WristConStart = inData.indexOf("W");
  int LoopModeStart = inData.indexOf("Lm");

  float angle[9];
  angle[0] = inData.substring(J1stepStart + 1, J2stepStart).toFloat();
  angle[1] = inData.substring(J2stepStart + 1, J3stepStart).toFloat();
  angle[2] = inData.substring(J3stepStart + 1, J4stepStart).toFloat();
  angle[3] = inData.substring(J4stepStart + 1, J5stepStart).toFloat();
  angle[4] = inData.substring(J5stepStart + 1, J6stepStart).toFloat();
  angle[5] = inData.substring(J6stepStart + 1, J7Start).toFloat();
  J7_In = inData.substring(J7Start + 2, J8Start).toFloat();
  J8_In = inData.substring(J8Start + 2, J9Start).toFloat();
  J9_In = inData.substring(J9Start + 2, SPstart).toFloat();
  angle[6] = J7_In;
  angle[7] = J8_In;
  angle[8] = J9_In;
  String SpeedType = inData.substring(SPstart + 1, SPstart + 2);
  float SpeedVal = inData.substring(SPstart + 2, AcStart).toFloat();
  float ACCspd = inData.substring(AcStart + 2, DcStart).toFloat();
  float DCCspd = inData.substring(DcStart + 2, RmStart).toFloat();
  float ACCramp = inData.substring(RmStart + 2, WristConStart).toFloat();
  WristCon = inData.substring(WristConStart + 1, LoopModeStart);
  String LoopMode = inData.substring(LoopModeStart + 2);
  parseLoopMode(LoopMode);

  // plan the move: fills stepDif[]/dir[]/axisFault[] and returns the fault count
  TotalAxisFault = planJointMove(angle, stepDif, dir, axisFault);

  //send move command if no axis limit error
  if (TotalAxisFault == 0 && KinematicError == 0) {
    resetEncoders();
    driveMotorsJ(abs(stepDif[0]), abs(stepDif[1]), abs(stepDif[2]), abs(stepDif[3]), abs(stepDif[4]), abs(stepDif[5]), abs(stepDif[6]), abs(stepDif[7]), abs(stepDif[8]), dir[0], dir[1], dir[2], dir[3], dir[4], dir[5], dir[6], dir[7], dir[8], SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
    checkEncoders();
    sendRobotPos();
  } else if (KinematicError == 1) {
    Alarm = "ER";
    delay(5);
    Serial.println(Alarm);
  } else {
    Alarm = "EL" + String(axisFault[0]) + String(axisFault[1]) + String(axisFault[2]) + String(axisFault[3]) + String(axisFault[4]) + String(axisFault[5]) + String(axisFault[6]) + String(axisFault[7]) + String(axisFault[8]);
    delay(5);
    Serial.println(Alarm);
  }


  inData = "";  // Clear recieved buffer
  ////////MOVE COMPLETE///////////
}

// ML - moveLinear
void cmd_moveLinear() {
  int J1dir;
  int J2dir;
  int J3dir;
  int J4dir;
  int J5dir;
  int J6dir;
  int J7dir;
  int J8dir;
  int J9dir;

  float curDelay;

  String nextCMDtype;
  String test;

  int J1axisFault = 0;
  int J2axisFault = 0;
  int J3axisFault = 0;
  int J4axisFault = 0;
  int J5axisFault = 0;
  int J6axisFault = 0;
  int J7axisFault = 0;
  int J8axisFault = 0;
  int J9axisFault = 0;
  int TotalAxisFault = 0;

  //String Alarm = "0";

  float curWayDis;
  float speedSP;

  float Xvect;
  float Yvect;
  float Zvect;
  float RZvect;
  float RYvect;
  float RXvect;

  int xStart = inData.indexOf("X");
  int yStart = inData.indexOf("Y");
  int zStart = inData.indexOf("Z");
  int rzStart = inData.indexOf("Rz");
  int ryStart = inData.indexOf("Ry");
  int rxStart = inData.indexOf("Rx");
  int J7Start = inData.indexOf("J7");
  int J8Start = inData.indexOf("J8");
  int J9Start = inData.indexOf("J9");
  int SPstart = inData.indexOf("S");
  int AcStart = inData.indexOf("Ac");
  int DcStart = inData.indexOf("Dc");
  int RmStart = inData.indexOf("Rm");
  int RndStart = inData.indexOf("Rnd");
  int WristConStart = inData.indexOf("W");
  int LoopModeStart = inData.indexOf("Lm");
  int DisWristStart = inData.indexOf("Q");


  xyzuvw_Temp[0] = inData.substring(xStart + 1, yStart).toFloat();
  xyzuvw_Temp[1] = inData.substring(yStart + 1, zStart).toFloat();
  xyzuvw_Temp[2] = inData.substring(zStart + 1, rzStart).toFloat();
  xyzuvw_Temp[3] = inData.substring(rzStart + 2, ryStart).toFloat();
  xyzuvw_Temp[4] = inData.substring(ryStart + 2, rxStart).toFloat();
  xyzuvw_Temp[5] = inData.substring(rxStart + 2, J7Start).toFloat();
  J7_In = inData.substring(J7Start + 2, J8Start).toFloat();
  J8_In = inData.substring(J8Start + 2, J9Start).toFloat();
  J9_In = inData.substring(J9Start + 2, SPstart).toFloat();

  String SpeedType = inData.substring(SPstart + 1, SPstart + 2);
  float SpeedVal = inData.substring(SPstart + 2, AcStart).toFloat();
  float ACCspd = inData.substring(AcStart + 2, DcStart).toFloat();
  float DCCspd = inData.substring(DcStart + 2, RmStart).toFloat();
  float ACCramp = inData.substring(RmStart + 2, RndStart).toFloat();
  float Rounding = inData.substring(RndStart + 3, WristConStart).toFloat();
  WristCon = inData.substring(WristConStart + 1, LoopModeStart);
  String LoopMode = inData.substring(LoopModeStart + 2, DisWristStart);
  String DisWrist = inData.substring(DisWristStart + 1);
  DisWrist.trim();

  parseLoopMode(LoopMode);


  ///// rounding logic /////
  if (cmdBuffer2 != "") {
    checkData = cmdBuffer2;
    checkData.trim();
    nextCMDtype = checkData.substring(0, 1);
    checkData = checkData.substring(2);
  }
  if (splineTrue == true and Rounding > 0 and nextCMDtype == "M") {
    //calculate new end point before rounding arc
    updatePos();
    //vector
    float Xvect = xyzuvw_Temp[0] - xyzuvw_Out[0];
    float Yvect = xyzuvw_Temp[1] - xyzuvw_Out[1];
    float Zvect = xyzuvw_Temp[2] - xyzuvw_Out[2];
    float RZvect = xyzuvw_Temp[3] - xyzuvw_Out[3];
    float RYvect = xyzuvw_Temp[4] - xyzuvw_Out[4];
    float RXvect = xyzuvw_Temp[5] - xyzuvw_Out[5];
    //start pos
    float Xstart = xyzuvw_Out[0];
    float Ystart = xyzuvw_Out[1];
    float Zstart = xyzuvw_Out[2];
    float RZstart = xyzuvw_Out[3];
    float RYstart = xyzuvw_Out[4];
    float RXstart = xyzuvw_Out[5];
    //line dist
    float lineDist = pow((pow((Xvect), 2) + pow((Yvect), 2) + pow((Zvect), 2) + pow((RZvect), 2) + pow((RYvect), 2) + pow((RXvect), 2)), .5);
    if (Rounding > (lineDist * .45)) {
      Rounding = lineDist * .45;
    }
    float newDistPerc = 1 - (Rounding / lineDist);
    //cropped destination (new end point before rounding arc)
    xyzuvw_In[0] = Xstart + (Xvect * newDistPerc);
    xyzuvw_In[1] = Ystart + (Yvect * newDistPerc);
    xyzuvw_In[2] = Zstart + (Zvect * newDistPerc);
    xyzuvw_In[3] = RZstart + (RZvect * newDistPerc);
    xyzuvw_In[4] = RYstart + (RYvect * newDistPerc);
    xyzuvw_In[5] = RXstart + (RXvect * newDistPerc);
    xStart = checkData.indexOf("X");
    yStart = checkData.indexOf("Y");
    zStart = checkData.indexOf("Z");
    rzStart = checkData.indexOf("Rz");
    ryStart = checkData.indexOf("Ry");
    rxStart = checkData.indexOf("Rx");
    J7Start = checkData.indexOf("J7");
    J8Start = checkData.indexOf("J8");
    J9Start = checkData.indexOf("J9");
    //get arc end point (next move in queue)
    rndArcEnd[0] = checkData.substring(xStart + 1, yStart).toFloat();
    rndArcEnd[1] = checkData.substring(yStart + 1, zStart).toFloat();
    rndArcEnd[2] = checkData.substring(zStart + 1, rzStart).toFloat();
    rndArcEnd[3] = checkData.substring(rzStart + 2, ryStart).toFloat();
    rndArcEnd[4] = checkData.substring(ryStart + 2, rxStart).toFloat();
    rndArcEnd[5] = checkData.substring(rxStart + 2, J7Start).toFloat();
    //arc vector
    Xvect = rndArcEnd[0] - xyzuvw_Temp[0];
    Yvect = rndArcEnd[1] - xyzuvw_Temp[1];
    Zvect = rndArcEnd[2] - xyzuvw_Temp[2];
    RZvect = rndArcEnd[3] - xyzuvw_Temp[3];
    RYvect = rndArcEnd[4] - xyzuvw_Temp[4];
    RXvect = rndArcEnd[5] - xyzuvw_Temp[5];
    //end arc start pos
    Xstart = xyzuvw_Temp[0];
    Ystart = xyzuvw_Temp[1];
    Zstart = xyzuvw_Temp[2];
    RZstart = xyzuvw_Temp[3];
    RYstart = xyzuvw_Temp[4];
    RXstart = xyzuvw_Temp[5];
    //line dist
    lineDist = pow((pow((Xvect), 2) + pow((Yvect), 2) + pow((Zvect), 2) + pow((RZvect), 2) + pow((RYvect), 2) + pow((RXvect), 2)), .5);
    if (Rounding > (lineDist * .45)) {
      Rounding = lineDist * .45;
    }
    newDistPerc = (Rounding / lineDist);
    //calculated arc end postion
    rndArcEnd[0] = Xstart + (Xvect * newDistPerc);
    rndArcEnd[1] = Ystart + (Yvect * newDistPerc);
    rndArcEnd[2] = Zstart + (Zvect * newDistPerc);
    rndArcEnd[3] = RZstart + (RZvect * newDistPerc);
    rndArcEnd[4] = RYstart + (RYvect * newDistPerc);
    rndArcEnd[5] = RXstart + (RXvect * newDistPerc);
    //calculate arc center point
    rndCalcCen[0] = (xyzuvw_In[0] + rndArcEnd[0]) / 2;
    rndCalcCen[1] = (xyzuvw_In[1] + rndArcEnd[1]) / 2;
    rndCalcCen[2] = (xyzuvw_In[2] + rndArcEnd[2]) / 2;
    rndCalcCen[3] = (xyzuvw_In[3] + rndArcEnd[3]) / 2;
    rndCalcCen[4] = (xyzuvw_In[4] + rndArcEnd[4]) / 2;
    rndCalcCen[5] = (xyzuvw_In[5] + rndArcEnd[5]) / 2;
    rndArcMid[0] = (xyzuvw_Temp[0] + rndCalcCen[0]) / 2;
    rndArcMid[1] = (xyzuvw_Temp[1] + rndCalcCen[1]) / 2;
    rndArcMid[2] = (xyzuvw_Temp[2] + rndCalcCen[2]) / 2;
    rndArcMid[3] = (xyzuvw_Temp[3] + rndCalcCen[3]) / 2;
    rndArcMid[4] = (xyzuvw_Temp[4] + rndCalcCen[4]) / 2;
    rndArcMid[5] = (xyzuvw_Temp[5] + rndCalcCen[5]) / 2;
    //set arc move to be executed
    rndData = "X" + String(rndArcMid[0]) + "Y" + String(rndArcMid[1]) + "Z" + String(rndArcMid[2]) + "Rz" + String(rndArcMid[3]) + "Ry" + String(rndArcMid[4]) + "Rx" + String(rndArcMid[5]) + "Ex" + String(rndArcEnd[0]) + "Ey" + String(rndArcEnd[1]) + "Ez" + String(rndArcEnd[2]) + "Tr" + String(xyzuvw_Temp[6]) + "S" + SpeedType + String(SpeedVal) + "Ac" + String(ACCspd) + "Dc" + String(DCCspd) + "Rm" + String(ACCramp) + "W" + WristCon;
    rndTrue = true;
  } else {
    updatePos();
    xyzuvw_In[0] = xyzuvw_Temp[0];
    xyzuvw_In[1] = xyzuvw_Temp[1];
    xyzuvw_In[2] = xyzuvw_Temp[2];
    xyzuvw_In[3] = xyzuvw_Temp[3];
    xyzuvw_In[4] = xyzuvw_Temp[4];
    xyzuvw_In[5] = xyzuvw_Temp[5];
  }



  //xyz vector
  Xvect = xyzuvw_In[0] - xyzuvw_Out[0];
  Yvect = xyzuvw_In[1] - xyzuvw_Out[1];
  Zvect = xyzuvw_In[2] - xyzuvw_Out[2];
  RZvect = xyzuvw_In[3] - xyzuvw_Out[3];
  RYvect = xyzuvw_In[4] - xyzuvw_Out[4];
  RXvect = xyzuvw_In[5] - xyzuvw_Out[5];


  //start pos
  float Xstart = xyzuvw_Out[0];
  float Ystart = xyzuvw_Out[1];
  float Zstart = xyzuvw_Out[2];
  float RZstart = xyzuvw_Out[3];
  float RYstart = xyzuvw_Out[4];
  float RXstart = xyzuvw_Out[5];


  //line dist and determine way point gap
  float lineDist = pow((pow((Xvect), 2) + pow((Yvect), 2) + pow((Zvect), 2) + pow((RZvect), 2) + pow((RYvect), 2) + pow((RXvect), 2)), .5);
  if (lineDist > 0) {

    float wayPts = lineDist / linWayDistSP;
    float wayPerc = 1 / wayPts;

    //pre calculate entire move and speeds

    SolveInverseKinematics();
    //calc destination motor steps for precalc
    int J1futStepM = (JangleOut[0] + jointAxisLimNeg[0]) * jointStepDeg[0];
    int J2futStepM = (JangleOut[1] + jointAxisLimNeg[1]) * jointStepDeg[1];
    int J3futStepM = (JangleOut[2] + jointAxisLimNeg[2]) * jointStepDeg[2];
    int J4futStepM = (JangleOut[3] + jointAxisLimNeg[3]) * jointStepDeg[3];
    int J5futStepM = (JangleOut[4] + jointAxisLimNeg[4]) * jointStepDeg[4];
    int J6futStepM = (JangleOut[5] + jointAxisLimNeg[5]) * jointStepDeg[5];

    //calc delta from current to destination fpr precalc
    int J1stepDif = jointStepM[0] - J1futStepM;
    int J2stepDif = jointStepM[1] - J2futStepM;
    int J3stepDif = jointStepM[2] - J3futStepM;
    int J4stepDif = jointStepM[3] - J4futStepM;
    int J5stepDif = jointStepM[4] - J5futStepM;
    int J6stepDif = jointStepM[5] - J6futStepM;

    //FIND HIGHEST STEP FOR PRECALC
    int HighStep = J1stepDif;
    if (J2stepDif > HighStep) {
      HighStep = J2stepDif;
    }
    if (J3stepDif > HighStep) {
      HighStep = J3stepDif;
    }
    if (J4stepDif > HighStep) {
      HighStep = J4stepDif;
    }
    if (J5stepDif > HighStep) {
      HighStep = J5stepDif;
    }
    if (J6stepDif > HighStep) {
      HighStep = J6stepDif;
    }


    /////PRE CALC SPEEDS//////
    float calcStepGap;

    //determine steps
    float ACCStep = HighStep * (ACCspd / 100);
    float NORStep = HighStep * ((100 - ACCspd - DCCspd) / 100);
    float DCCStep = HighStep * (DCCspd / 100);

    //set speed for seconds or mm per sec
    if (SpeedType == "s") {
      speedSP = (SpeedVal * 1000000) * 1.2;
    } else if ((SpeedType == "m")) {
      speedSP = ((lineDist / SpeedVal) * 1000000) * 1.2;
    }

    //calc step gap for seconds or mm per sec
    if (SpeedType == "s" or SpeedType == "m") {
      float zeroStepGap = speedSP / HighStep;
      float zeroACCstepInc = (zeroStepGap * (100 / ACCramp)) / ACCStep;
      float zeroACCtime = ((ACCStep)*zeroStepGap) + ((ACCStep - 9) * (((ACCStep) * (zeroACCstepInc / 2))));
      float zeroNORtime = NORStep * zeroStepGap;
      float zeroDCCstepInc = (zeroStepGap * (100 / ACCramp)) / DCCStep;
      float zeroDCCtime = ((DCCStep)*zeroStepGap) + ((DCCStep - 9) * (((DCCStep) * (zeroDCCstepInc / 2))));
      float zeroTOTtime = zeroACCtime + zeroNORtime + zeroDCCtime;
      float overclockPerc = speedSP / zeroTOTtime;
      calcStepGap = zeroStepGap * overclockPerc;
      if (calcStepGap <= minSpeedDelay) {
        calcStepGap = minSpeedDelay;
        speedViolation = "1";
      }
    }

    //calc step gap for percentage
    else if (SpeedType == "p") {
      calcStepGap = minSpeedDelay / (SpeedVal / 100);
    }

    //calculate final step increments
    float calcACCstepInc = (calcStepGap * (100 / ACCramp)) / ACCStep;
    float calcDCCstepInc = (calcStepGap * (100 / ACCramp)) / DCCStep;
    float calcACCstartDel = (calcACCstepInc * ACCStep) * 2;
    float calcDCCendDel = (calcDCCstepInc * DCCStep) * 2;


    //calc way pt speeds
    float ACCwayPts = wayPts * (ACCspd / 100);
    float NORwayPts = wayPts * ((100 - ACCspd - DCCspd) / 100);
    float DCCwayPts = wayPts * (DCCspd / 100);

    //calc way inc for lin way steps
    float ACCwayInc = (calcACCstartDel - calcStepGap) / ACCwayPts;
    float DCCwayInc = (calcDCCendDel - calcStepGap) / DCCwayPts;

    //set starting delsy
    if (rndTrue == true) {
      curDelay = rndSpeed;
    } else {
      curDelay = calcACCstartDel;
    }


    // calc external axis way pt moves
    int J7futStepM = (J7_In + jointAxisLimNeg[6]) * jointStepDeg[6];
    int J7stepDif = (jointStepM[6] - J7futStepM) / (wayPts - 1);
    int J8futStepM = (J8_In + jointAxisLimNeg[7]) * jointStepDeg[7];
    int J8stepDif = (jointStepM[7] - J8futStepM) / (wayPts - 1);
    int J9futStepM = (J9_In + jointAxisLimNeg[8]) * jointStepDeg[8];
    int J9stepDif = (jointStepM[8] - J9futStepM) / (wayPts - 1);


    if (J7stepDif <= 0) {
      J7dir = 1;
    } else {
      J7dir = 0;
    }

    if (J8stepDif <= 0) {
      J8dir = 1;
    } else {
      J8dir = 0;
    }

    if (J9stepDif <= 0) {
      J9dir = 1;
    } else {
      J9dir = 0;
    }


    resetEncoders();
    /////////////////////////////////////////////////
    //loop through waypoints
    for (int i = 0; i <= wayPts + 1; i++) {

      ////DELAY CALC/////
      if (i <= ACCwayPts) {
        curDelay = curDelay - (ACCwayInc);
      } else if (i >= (wayPts - DCCwayPts)) {
        curDelay = curDelay + (DCCwayInc);
      } else {
        curDelay = calcStepGap;
      }


      curDelay = calcStepGap;

      float curWayPerc = wayPerc * i;
      if (curWayPerc > 1.0f) curWayPerc = 1.0f;  // loop runs to wayPts+1; clamp so we don't overshoot the endpoint
      xyzuvw_In[0] = Xstart + (Xvect * curWayPerc);
      xyzuvw_In[1] = Ystart + (Yvect * curWayPerc);
      xyzuvw_In[2] = Zstart + (Zvect * curWayPerc);
      xyzuvw_In[3] = RZstart + (RZvect * curWayPerc);
      xyzuvw_In[4] = RYstart + (RYvect * curWayPerc);
      xyzuvw_In[5] = RXstart + (RXvect * curWayPerc);

      SolveInverseKinematics();

      //calc destination motor steps
      int J1futStepM = (JangleOut[0] + jointAxisLimNeg[0]) * jointStepDeg[0];
      int J2futStepM = (JangleOut[1] + jointAxisLimNeg[1]) * jointStepDeg[1];
      int J3futStepM = (JangleOut[2] + jointAxisLimNeg[2]) * jointStepDeg[2];
      int J4futStepM = (JangleOut[3] + jointAxisLimNeg[3]) * jointStepDeg[3];
      int J5futStepM = (JangleOut[4] + jointAxisLimNeg[4]) * jointStepDeg[4];
      int J6futStepM = (JangleOut[5] + jointAxisLimNeg[5]) * jointStepDeg[5];

      //calc delta from current to destination
      int J1stepDif = jointStepM[0] - J1futStepM;
      int J2stepDif = jointStepM[1] - J2futStepM;
      int J3stepDif = jointStepM[2] - J3futStepM;
      int J4stepDif = jointStepM[3] - J4futStepM;
      int J5stepDif = jointStepM[4] - J5futStepM;
      int J6stepDif = jointStepM[5] - J6futStepM;

      //determine motor directions
      J1dir = (J1stepDif <= 0) ? 1 : 0;
      J2dir = (J2stepDif <= 0) ? 1 : 0;
      J3dir = (J3stepDif <= 0) ? 1 : 0;
      J4dir = (J4stepDif <= 0) ? 1 : 0;
      J5dir = (J5stepDif <= 0) ? 1 : 0;
      J6dir = (J6stepDif <= 0) ? 1 : 0;

      //determine if requested position is within axis limits
      J1axisFault = axisLimitFault(J1dir, jointStepM[0], J1stepDif, jointStepLim[0]);
      J2axisFault = axisLimitFault(J2dir, jointStepM[1], J2stepDif, jointStepLim[1]);
      J3axisFault = axisLimitFault(J3dir, jointStepM[2], J3stepDif, jointStepLim[2]);
      J4axisFault = axisLimitFault(J4dir, jointStepM[3], J4stepDif, jointStepLim[3]);
      J5axisFault = axisLimitFault(J5dir, jointStepM[4], J5stepDif, jointStepLim[4]);
      J6axisFault = axisLimitFault(J6dir, jointStepM[5], J6stepDif, jointStepLim[5]);
      J7axisFault = axisLimitFault(J7dir, jointStepM[6], J7stepDif, jointStepLim[6]);
      J8axisFault = axisLimitFault(J8dir, jointStepM[7], J8stepDif, jointStepLim[7]);
      J9axisFault = axisLimitFault(J9dir, jointStepM[8], J9stepDif, jointStepLim[8]);
      TotalAxisFault = J1axisFault + J2axisFault + J3axisFault + J4axisFault + J5axisFault + J6axisFault + J7axisFault + J8axisFault + J9axisFault;

      //send move command if no axis limit error
      if (TotalAxisFault == 0 && KinematicError == 0) {
        driveMotorsL(abs(J1stepDif), abs(J2stepDif), abs(J3stepDif), abs(J4stepDif), abs(J5stepDif), abs(J6stepDif), abs(J7stepDif), abs(J8stepDif), abs(J9stepDif), J1dir, J2dir, J3dir, J4dir, J5dir, J6dir, J7dir, J8dir, J9dir, curDelay);
        updatePos();
        rndSpeed = curDelay;
      } else if (KinematicError == 1) {
        Alarm = "ER";
        if (splineTrue == false) {
          delay(5);
          Serial.println(Alarm);
        }
      } else {
        Alarm = "EL" + String(J1axisFault) + String(J2axisFault) + String(J3axisFault) + String(J4axisFault) + String(J5axisFault) + String(J6axisFault) + String(J7axisFault) + String(J8axisFault) + String(J9axisFault);
        if (splineTrue == false) {
          delay(5);
          Serial.println(Alarm);
        }
      }
    }
  }

  checkEncoders();
  if (splineTrue == false) {
    sendRobotPos();
  }
  inData = "";  // Clear recieved buffer
  ////////MOVE COMPLETE///////////
}

// MJ - moveJcmd
void cmd_moveJcmd() {
  moveJ(inData, true, false, false);
}

// MG - moveG
void cmd_moveG() {
  moveJ(inData, true, false, true);
}

// DG - deleteProgram
void cmd_deleteProgram() {
  SD.begin(BUILTIN_SDCARD);
  int fileStart = inData.indexOf("Fn");
  String filename = inData.substring(fileStart + 2);
  const char *fn = filename.c_str();
  if (SD.exists(fn)) {
    deleteSD(filename);
    Serial.println("P");
  } else {
    Serial.println("F");
  }
}

// RG - readFiles
void cmd_readFiles() {
  File root;
  SD.begin(BUILTIN_SDCARD);
  root = SD.open("/");
  printDirectory(root, 0);
}

// WC - writeCommand
void cmd_writeCommand() {
  SD.begin(BUILTIN_SDCARD);
  int fileStart = inData.indexOf("Fn");
  String filename = inData.substring(fileStart + 2);
  const char *fn = filename.c_str();
  String info = inData.substring(0, fileStart);
  writeSD(fn, info);
  //moveJ(info, false, true, false);
  sendRobotPos();
}

// PG - playProgram
void cmd_playProgram() {
  File gcFile;
  String Cmd;
  SD.begin(BUILTIN_SDCARD);
  int fileStart = inData.indexOf("Fn");
  String filename = inData.substring(fileStart + 2);
  const char *fn = filename.c_str();
  gcFile = SD.open(fn);
  if (!gcFile) {
    Serial.println("EG");
    while (1)
      ;
  }
  while (gcFile.available() && estopActive == false) {
    Cmd = gcFile.readStringUntil('\n');
    //CARTESIAN CMD
    if (Cmd.substring(0, 1) == "X") {
      updatePos();
      moveJ(Cmd, false, false, true);
    }
    //PRECALC'D CMD - not currently used, needs position handling
    else {
      int i1 = Cmd.indexOf(',');
      int i2 = Cmd.indexOf(',', i1 + 1);
      int i3 = Cmd.indexOf(',', i2 + 1);
      int i4 = Cmd.indexOf(',', i3 + 1);
      int i5 = Cmd.indexOf(',', i4 + 1);
      int i6 = Cmd.indexOf(',', i5 + 1);
      int i7 = Cmd.indexOf(',', i6 + 1);
      int i8 = Cmd.indexOf(',', i7 + 1);
      int i9 = Cmd.indexOf(',', i8 + 1);
      int i10 = Cmd.indexOf(',', i9 + 1);
      int i11 = Cmd.indexOf(',', i10 + 1);
      int i12 = Cmd.indexOf(',', i11 + 1);
      int i13 = Cmd.indexOf(',', i12 + 1);
      int i14 = Cmd.indexOf(',', i13 + 1);
      int i15 = Cmd.indexOf(',', i14 + 1);
      int i16 = Cmd.indexOf(',', i15 + 1);
      int i17 = Cmd.indexOf(',', i16 + 1);
      int i18 = Cmd.indexOf(',', i17 + 1);
      int i19 = Cmd.indexOf(',', i18 + 1);
      int i20 = Cmd.indexOf(',', i19 + 1);
      int i21 = Cmd.indexOf(',', i20 + 1);
      int i22 = Cmd.indexOf(',', i21 + 1);
      int i23 = Cmd.indexOf(',', i22 + 1);
      int J1step = Cmd.substring(0, i1).toInt();
      int J2step = Cmd.substring(i1 + 1, i2).toInt();
      int J3step = Cmd.substring(i2 + 1, i3).toInt();
      int J4step = Cmd.substring(i3 + 1, i4).toInt();
      int J5step = Cmd.substring(i4 + 1, i5).toInt();
      int J6step = Cmd.substring(i5 + 1, i6).toInt();
      int J7step = Cmd.substring(i6 + 1, i7).toInt();
      int J8step = Cmd.substring(i7 + 1, i8).toInt();
      int J9step = Cmd.substring(i8 + 1, i9).toInt();
      int J1dir = Cmd.substring(i9 + 1, i10).toInt();
      int J2dir = Cmd.substring(i10 + 1, i11).toInt();
      int J3dir = Cmd.substring(i11 + 1, i12).toInt();
      int J4dir = Cmd.substring(i12 + 1, i13).toInt();
      int J5dir = Cmd.substring(i13 + 1, i14).toInt();
      int J6dir = Cmd.substring(i14 + 1, i15).toInt();
      int J7dir = Cmd.substring(i15 + 1, i16).toInt();
      int J8dir = Cmd.substring(i16 + 1, i17).toInt();
      int J9dir = Cmd.substring(i17 + 1, i18).toInt();
      String SpeedType = Cmd.substring(i18 + 1, i19);
      float SpeedVal = Cmd.substring(i19 + 1, i20).toFloat();
      float ACCspd = Cmd.substring(i20 + 1, i21).toFloat();
      float DCCspd = Cmd.substring(i21 + 1, i22).toFloat();
      float ACCramp = Cmd.substring(i22 + 1).toFloat();
      driveMotorsG(J1step, J2step, J3step, J4step, J5step, J6step, J7step, J8step, J9step, J1dir, J2dir, J3dir, J4dir, J5dir, J6dir, J7dir, J8dir, J9dir, SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
    }
  }
  gcFile.close();
  sendRobotPos();
}

// WG - writePreCalcMove
void cmd_writePreCalcMove() {
  int J1dir;
  int J2dir;
  int J3dir;
  int J4dir;
  int J5dir;
  int J6dir;
  int J7dir;
  int J8dir;
  int J9dir;

  int J1axisFault = 0;
  int J2axisFault = 0;
  int J3axisFault = 0;
  int J4axisFault = 0;
  int J5axisFault = 0;
  int J6axisFault = 0;
  int J7axisFault = 0;
  int J8axisFault = 0;
  int J9axisFault = 0;
  int TotalAxisFault = 0;

  String info;

  int xStart = inData.indexOf("X");
  int yStart = inData.indexOf("Y");
  int zStart = inData.indexOf("Z");
  int rzStart = inData.indexOf("Rz");
  int ryStart = inData.indexOf("Ry");
  int rxStart = inData.indexOf("Rx");
  int J7Start = inData.indexOf("J7");
  int J8Start = inData.indexOf("J8");
  int J9Start = inData.indexOf("J9");
  int SPstart = inData.indexOf("S");
  int AcStart = inData.indexOf("Ac");
  int DcStart = inData.indexOf("Dc");
  int RmStart = inData.indexOf("Rm");
  int RndStart = inData.indexOf("Rnd");
  int WristConStart = inData.indexOf("W");
  int LoopModeStart = inData.indexOf("Lm");
  int fileStart = inData.indexOf("Fn");

  xyzuvw_In[0] = inData.substring(xStart + 1, yStart).toFloat();
  xyzuvw_In[1] = inData.substring(yStart + 1, zStart).toFloat();
  xyzuvw_In[2] = inData.substring(zStart + 1, rzStart).toFloat();
  xyzuvw_In[3] = inData.substring(rzStart + 2, ryStart).toFloat();
  xyzuvw_In[4] = inData.substring(ryStart + 2, rxStart).toFloat();
  xyzuvw_In[5] = inData.substring(rxStart + 2, J7Start).toFloat();
  J7_In = inData.substring(J7Start + 2, J8Start).toFloat();
  J8_In = inData.substring(J8Start + 2, J9Start).toFloat();
  J9_In = inData.substring(J9Start + 2, SPstart).toFloat();

  String SpeedType = inData.substring(SPstart + 1, SPstart + 2);
  float SpeedVal = inData.substring(SPstart + 2, AcStart).toFloat();
  float ACCspd = inData.substring(AcStart + 2, DcStart).toFloat();
  float DCCspd = inData.substring(DcStart + 2, RmStart).toFloat();
  float ACCramp = inData.substring(RmStart + 2, RndStart).toFloat();
  float Rounding = inData.substring(RndStart + 3, WristConStart).toFloat();
  WristCon = inData.substring(WristConStart + 1, LoopModeStart);
  String LoopMode = inData.substring(LoopModeStart + 2, fileStart);
  String filename = inData.substring(fileStart + 2);

  parseLoopMode(LoopMode);

  SolveInverseKinematics();

  //calc destination motor steps
  int J1futStepM = (JangleOut[0] + jointAxisLimNeg[0]) * jointStepDeg[0];
  int J2futStepM = (JangleOut[1] + jointAxisLimNeg[1]) * jointStepDeg[1];
  int J3futStepM = (JangleOut[2] + jointAxisLimNeg[2]) * jointStepDeg[2];
  int J4futStepM = (JangleOut[3] + jointAxisLimNeg[3]) * jointStepDeg[3];
  int J5futStepM = (JangleOut[4] + jointAxisLimNeg[4]) * jointStepDeg[4];
  int J6futStepM = (JangleOut[5] + jointAxisLimNeg[5]) * jointStepDeg[5];
  int J7futStepM = (J7_In + jointAxisLimNeg[6]) * jointStepDeg[6];
  int J8futStepM = (J8_In + jointAxisLimNeg[7]) * jointStepDeg[7];
  int J9futStepM = (J9_In + jointAxisLimNeg[8]) * jointStepDeg[8];


  //calc delta from current to destination
  int J1stepDif = jointStepM[0] - J1futStepM;
  int J2stepDif = jointStepM[1] - J2futStepM;
  int J3stepDif = jointStepM[2] - J3futStepM;
  int J4stepDif = jointStepM[3] - J4futStepM;
  int J5stepDif = jointStepM[4] - J5futStepM;
  int J6stepDif = jointStepM[5] - J6futStepM;
  int J7stepDif = jointStepM[6] - J7futStepM;
  int J8stepDif = jointStepM[7] - J8futStepM;
  int J9stepDif = jointStepM[8] - J9futStepM;

  //set step
  jointStepM[0] = J1futStepM;
  jointStepM[1] = J2futStepM;
  jointStepM[2] = J3futStepM;
  jointStepM[3] = J4futStepM;
  jointStepM[4] = J5futStepM;
  jointStepM[5] = J6futStepM;
  jointStepM[6] = J7futStepM;
  jointStepM[7] = J8futStepM;
  jointStepM[8] = J9futStepM;

  //determine motor directions
  J1dir = (J1stepDif <= 0) ? 1 : 0;
  J2dir = (J2stepDif <= 0) ? 1 : 0;
  J3dir = (J3stepDif <= 0) ? 1 : 0;
  J4dir = (J4stepDif <= 0) ? 1 : 0;
  J5dir = (J5stepDif <= 0) ? 1 : 0;
  J6dir = (J6stepDif <= 0) ? 1 : 0;
  J7dir = (J7stepDif <= 0) ? 1 : 0;
  J8dir = (J8stepDif <= 0) ? 1 : 0;
  J9dir = (J9stepDif <= 0) ? 1 : 0;


  //determine if requested position is within axis limits
  J1axisFault = axisLimitFault(J1dir, jointStepM[0], J1stepDif, jointStepLim[0]);
  J2axisFault = axisLimitFault(J2dir, jointStepM[1], J2stepDif, jointStepLim[1]);
  J3axisFault = axisLimitFault(J3dir, jointStepM[2], J3stepDif, jointStepLim[2]);
  J4axisFault = axisLimitFault(J4dir, jointStepM[3], J4stepDif, jointStepLim[3]);
  J5axisFault = axisLimitFault(J5dir, jointStepM[4], J5stepDif, jointStepLim[4]);
  J6axisFault = axisLimitFault(J6dir, jointStepM[5], J6stepDif, jointStepLim[5]);
  J7axisFault = axisLimitFault(J7dir, jointStepM[6], J7stepDif, jointStepLim[6]);
  J8axisFault = axisLimitFault(J8dir, jointStepM[7], J8stepDif, jointStepLim[7]);
  J9axisFault = axisLimitFault(J9dir, jointStepM[8], J9stepDif, jointStepLim[8]);
  TotalAxisFault = J1axisFault + J2axisFault + J3axisFault + J4axisFault + J5axisFault + J6axisFault + J7axisFault + J8axisFault + J9axisFault;


  //send move command if no axis limit error
  if (TotalAxisFault == 0 && KinematicError == 0) {
    info = String(abs(J1stepDif)) + "," + String(abs(J2stepDif)) + "," + String(abs(J3stepDif)) + "," + String(abs(J4stepDif)) + "," + String(abs(J5stepDif)) + "," + String(abs(J6stepDif)) + "," + String(abs(J7stepDif)) + "," + String(abs(J8stepDif)) + "," + String(abs(J9stepDif)) + "," + String(J1dir) + "," + String(J2dir) + "," + String(J3dir) + "," + String(J4dir) + "," + String(J5dir) + "," + String(J6dir) + "," + String(J7dir) + "," + String(J8dir) + "," + String(J9dir) + "," + String(SpeedType) + "," + String(SpeedVal) + "," + String(ACCspd) + "," + String(DCCspd) + "," + String(ACCramp);
    writeSD(filename, info);
    sendRobotPos();
  } else if (KinematicError == 1) {
    Alarm = "ER";
    delay(5);
    Serial.println(Alarm);
    Alarm = "0";
  } else {
    Alarm = "EL" + String(J1axisFault) + String(J2axisFault) + String(J3axisFault) + String(J4axisFault) + String(J5axisFault) + String(J6axisFault) + String(J7axisFault) + String(J8axisFault) + String(J9axisFault);
    delay(5);
    Serial.println(Alarm);
    Alarm = "0";
  }

  inData = "";  // Clear recieved buffer
  ////////MOVE COMPLETE///////////
}

// MC - moveCircle
void cmd_moveCircle() {

  int dir[9], stepDif[9], axisFault[9] = { 0 };
  int TotalAxisFault = 0;

  String Alarm = "0";
  float curWayDis;
  float speedSP;
  float Xvect;
  float Yvect;
  float Zvect;
  float calcStepGap;
  float theta;
  int Cdir;
  float axis[3];
  float axisTemp[3];
  float startVect[3];
  float Rotation[3][3];
  float DestPt[3];
  float a;
  float b;
  float c;
  float d;
  float aa;
  float bb;
  float cc;
  float dd;
  float bc;
  float ad;
  float ac;
  float ab;
  float bd;
  float cd;

  int xStart = inData.indexOf("Cx");
  int yStart = inData.indexOf("Cy");
  int zStart = inData.indexOf("Cz");
  int rzStart = inData.indexOf("Rz");
  int ryStart = inData.indexOf("Ry");
  int rxStart = inData.indexOf("Rx");
  int xMidIndex = inData.indexOf("Bx");
  int yMidIndex = inData.indexOf("By");
  int zMidIndex = inData.indexOf("Bz");
  int xEndIndex = inData.indexOf("Px");
  int yEndIndex = inData.indexOf("Py");
  int zEndIndex = inData.indexOf("Pz");
  int tStart = inData.indexOf("Tr");
  int SPstart = inData.indexOf("S");
  int AcStart = inData.indexOf("Ac");
  int DcStart = inData.indexOf("Dc");
  int RmStart = inData.indexOf("Rm");
  int WristConStart = inData.indexOf("W");
  int LoopModeStart = inData.indexOf("Lm");


  float xBeg = inData.substring(xStart + 2, yStart).toFloat();
  float yBeg = inData.substring(yStart + 2, zStart).toFloat();
  float zBeg = inData.substring(zStart + 2, rzStart).toFloat();
  float rzBeg = inData.substring(rzStart + 2, ryStart).toFloat();
  float ryBeg = inData.substring(ryStart + 2, rxStart).toFloat();
  float rxBeg = inData.substring(rxStart + 2, xMidIndex).toFloat();
  float xMid = inData.substring(xMidIndex + 2, yMidIndex).toFloat();
  float yMid = inData.substring(yMidIndex + 2, zMidIndex).toFloat();
  float zMid = inData.substring(zMidIndex + 2, xEndIndex).toFloat();
  float xEnd = inData.substring(xEndIndex + 2, yEndIndex).toFloat();
  float yEnd = inData.substring(yEndIndex + 2, zEndIndex).toFloat();
  float zEnd = inData.substring(zEndIndex + 2, tStart).toFloat();
  xyzuvw_In[6] = inData.substring(tStart + 2, SPstart).toFloat();
  String SpeedType = inData.substring(SPstart + 1, SPstart + 2);
  float SpeedVal = inData.substring(SPstart + 2, AcStart).toFloat();
  float ACCspd = inData.substring(AcStart + 2, DcStart).toFloat();
  float DCCspd = inData.substring(DcStart + 2, RmStart).toFloat();
  float ACCramp = inData.substring(RmStart + 2, WristConStart).toFloat();
  WristCon = inData.substring(WristConStart + 1, LoopModeStart);
  String LoopMode = inData.substring(LoopModeStart + 2);
  parseLoopMode(LoopMode);

  //calc vector from start point of circle (mid) to center of circle (beg)
  Xvect = xMid - xBeg;
  Yvect = yMid - yBeg;
  Zvect = zMid - zBeg;
  //get radius - distance from first point (center of circle) to second point (start point of circle)
  float Radius = pow((pow((Xvect), 2) + pow((Yvect), 2) + pow((Zvect), 2)), .5);

  //set center coordinates of circle to first point (beg) as this is the center of our circle
  float Px = xBeg;
  float Py = yBeg;
  float Pz = zBeg;

  //define start vetor (mid) point is start of circle
  startVect[0] = (xMid - Px);
  startVect[1] = (yMid - Py);
  startVect[2] = (zMid - Pz);
  //get vectors from center of circle to  mid target (start) and end target then normalize
  float vect_Bmag = pow((pow((xMid - Px), 2) + pow((yMid - Py), 2) + pow((zMid - Pz), 2)), .5);
  float vect_Bx = (xMid - Px) / vect_Bmag;
  float vect_By = (yMid - Py) / vect_Bmag;
  float vect_Bz = (zMid - Pz) / vect_Bmag;
  float vect_Cmag = pow((pow((xEnd - Px), 2) + pow((yEnd - Py), 2) + pow((zEnd - Pz), 2)), .5);
  float vect_Cx = (xEnd - Px) / vect_Cmag;
  float vect_Cy = (yEnd - Py) / vect_Cmag;
  float vect_Cz = (zEnd - Pz) / vect_Cmag;
  //get cross product of vectors b & c than apply to axis matrix
  float CrossX = (vect_By * vect_Cz) - (vect_Bz * vect_Cy);
  float CrossY = (vect_Bz * vect_Cx) - (vect_Bx * vect_Cz);
  float CrossZ = (vect_Bx * vect_Cy) - (vect_By * vect_Cx);
  axis[0] = CrossX / sqrt((CrossX * CrossX) + (CrossY * CrossY) + (CrossZ * CrossZ));
  axis[1] = CrossY / sqrt((CrossX * CrossX) + (CrossY * CrossY) + (CrossZ * CrossZ));
  axis[2] = CrossZ / sqrt((CrossX * CrossX) + (CrossY * CrossY) + (CrossZ * CrossZ));
  //get radian angle between vectors using acos of dot product
  float BCradians = acos((vect_Bx * vect_Cx + vect_By * vect_Cy + vect_Bz * vect_Cz) / (sqrt(pow(vect_Bx, 2) + pow(vect_By, 2) + pow(vect_Bz, 2)) * sqrt(pow(vect_Cx, 2) + pow(vect_Cy, 2) + pow(vect_Cz, 2))));
  //get arc degree
  float ABdegrees = degrees(BCradians);
  //get direction from angle
  if (ABdegrees > 0) {
    Cdir = 1;
  } else {
    Cdir = -1;
  }

  //get circumference and calc way pt gap
  float lineDist = 2 * 3.14159265359 * Radius;
  float wayPts = lineDist / linWayDistSP;

  // Guard degenerate geometry (coincident points -> NaN/Inf radius) so we never
  // command garbage joint targets.
  if (!isValidResult(Radius) || !isValidResult(wayPts) || wayPts < 1) {
    KinematicError = 1;
    delay(5);
    Serial.println("ER");
    return;
  }

  float wayPerc = 1 / wayPts;
  //cacl way pt angle
  float theta_Deg = ((360 * Cdir) / (wayPts));

  //determine steps
  int HighStep = lineDist / .05;
  float ACCStep = HighStep * (ACCspd / 100);
  float NORStep = HighStep * ((100 - ACCspd - DCCspd) / 100);
  float DCCStep = HighStep * (DCCspd / 100);

  //set speed for seconds or mm per sec
  if (SpeedType == "s") {
    speedSP = (SpeedVal * 1000000) * 1.75;
  } else if (SpeedType == "m") {
    speedSP = ((lineDist / SpeedVal) * 1000000) * 1.75;
  }

  //calc step gap for seconds or mm per sec
  if (SpeedType == "s" or SpeedType == "m") {
    float zeroStepGap = speedSP / HighStep;
    float zeroACCstepInc = (zeroStepGap * (100 / ACCramp)) / ACCStep;
    float zeroACCtime = ((ACCStep)*zeroStepGap) + ((ACCStep - 9) * (((ACCStep) * (zeroACCstepInc / 2))));
    float zeroNORtime = NORStep * zeroStepGap;
    float zeroDCCstepInc = (zeroStepGap * (100 / ACCramp)) / DCCStep;
    float zeroDCCtime = ((DCCStep)*zeroStepGap) + ((DCCStep - 9) * (((DCCStep) * (zeroDCCstepInc / 2))));
    float zeroTOTtime = zeroACCtime + zeroNORtime + zeroDCCtime;
    float overclockPerc = speedSP / zeroTOTtime;
    calcStepGap = zeroStepGap * overclockPerc;
    if (calcStepGap <= minSpeedDelay) {
      calcStepGap = minSpeedDelay;
      speedViolation = "1";
    }
  }

  //calc step gap for percentage
  else if (SpeedType == "p") {
    calcStepGap = minSpeedDelay / (SpeedVal / 100);
  }

  //calculate final step increments
  float calcACCstepInc = (calcStepGap * (100 / ACCramp)) / ACCStep;
  float calcDCCstepInc = (calcStepGap * (100 / ACCramp)) / DCCStep;
  float calcACCstartDel = (calcACCstepInc * ACCStep) * 2;
  float calcDCCendDel = (calcDCCstepInc * DCCStep) * 2;


  //calc way pt speeds
  float ACCwayPts = wayPts * (ACCspd / 100);
  float NORwayPts = wayPts * ((100 - ACCspd - DCCspd) / 100);
  float DCCwayPts = wayPts * (DCCspd / 100);

  //calc way inc for lin way steps
  float ACCwayInc = (calcACCstartDel - calcStepGap) / ACCwayPts;
  float DCCwayInc = (calcDCCendDel - calcStepGap) / DCCwayPts;

  //set starting delsy
  float curDelay = calcACCstartDel;

  //set starting angle first way pt
  float cur_deg = theta_Deg;

  /////////////////////////////////////
  //loop through waypoints
  ////////////////////////////////////

  resetEncoders();

  for (int i = 1; i <= wayPts; i++) {

    theta = radians(cur_deg);
    //use euler rodrigues formula to find rotation vector
    a = cos(theta / 2.0);
    b = -axis[0] * sin(theta / 2.0);
    c = -axis[1] * sin(theta / 2.0);
    d = -axis[2] * sin(theta / 2.0);
    aa = a * a;
    bb = b * b;
    cc = c * c;
    dd = d * d;
    bc = b * c;
    ad = a * d;
    ac = a * c;
    ab = a * b;
    bd = b * d;
    cd = c * d;
    Rotation[0][0] = aa + bb - cc - dd;
    Rotation[0][1] = 2 * (bc + ad);
    Rotation[0][2] = 2 * (bd - ac);
    Rotation[1][0] = 2 * (bc - ad);
    Rotation[1][1] = aa + cc - bb - dd;
    Rotation[1][2] = 2 * (cd + ab);
    Rotation[2][0] = 2 * (bd + ac);
    Rotation[2][1] = 2 * (cd - ab);
    Rotation[2][2] = aa + dd - bb - cc;

    //get product of current rotation and start vector
    DestPt[0] = (Rotation[0][0] * startVect[0]) + (Rotation[0][1] * startVect[1]) + (Rotation[0][2] * startVect[2]);
    DestPt[1] = (Rotation[1][0] * startVect[0]) + (Rotation[1][1] * startVect[1]) + (Rotation[1][2] * startVect[2]);
    DestPt[2] = (Rotation[2][0] * startVect[0]) + (Rotation[2][1] * startVect[1]) + (Rotation[2][2] * startVect[2]);

    ////DELAY CALC/////
    if (i <= ACCwayPts) {
      curDelay = curDelay - (ACCwayInc);
    } else if (i >= (wayPts - DCCwayPts)) {
      curDelay = curDelay + (DCCwayInc);
    } else {
      curDelay = calcStepGap;
    }

    //shift way pts back to orignal origin and calc kinematics for way pt movement
    xyzuvw_In[0] = (DestPt[0]) + Px;
    xyzuvw_In[1] = (DestPt[1]) + Py;
    xyzuvw_In[2] = (DestPt[2]) + Pz;
    xyzuvw_In[3] = rzBeg;
    xyzuvw_In[4] = ryBeg;
    xyzuvw_In[5] = rxBeg;

    SolveInverseKinematics();

    //plan the move (arm only; external axes stay put)
    float angle[6] = { JangleOut[0], JangleOut[1], JangleOut[2], JangleOut[3], JangleOut[4], JangleOut[5] };
    TotalAxisFault = planArmMove(angle, stepDif, dir, axisFault);



    if (TotalAxisFault == 0 && KinematicError == 0) {
      driveMotorsL(abs(stepDif[0]), abs(stepDif[1]), abs(stepDif[2]), abs(stepDif[3]), abs(stepDif[4]), abs(stepDif[5]), abs(stepDif[6]), abs(stepDif[7]), abs(stepDif[8]), dir[0], dir[1], dir[2], dir[3], dir[4], dir[5], dir[6], dir[7], dir[8], curDelay);
    } else if (KinematicError == 1) {
      Alarm = "ER";
      delay(5);
      Serial.println(Alarm);
    } else {
      Alarm = "EL" + String(axisFault[0]) + String(axisFault[1]) + String(axisFault[2]) + String(axisFault[3]) + String(axisFault[4]) + String(axisFault[5]);
      delay(5);
      Serial.println(Alarm);
    }


    //increment angle
    cur_deg += theta_Deg;
  }

  checkEncoders();
  sendRobotPos();


  inData = "";  // Clear recieved buffer
  ////////MOVE COMPLETE///////////
}

// MA - moveArc
void cmd_moveArc() {

  if (rndTrue == true) {
    inData = rndData;
  }

  float curDelay;

  int dir[9], stepDif[9], axisFault[9] = { 0 };
  int TotalAxisFault = 0;

  //String Alarm = "0";
  float curWayDis;
  float speedSP;
  float Xvect;
  float Yvect;
  float Zvect;
  float calcStepGap;
  float theta;
  float axis[3];
  float axisTemp[3];
  float startVect[3];
  float Rotation[3][3];
  float DestPt[3];
  float a;
  float b;
  float c;
  float d;
  float aa;
  float bb;
  float cc;
  float dd;
  float bc;
  float ad;
  float ac;
  float ab;
  float bd;
  float cd;

  int xMidIndex = inData.indexOf("X");
  int yMidIndex = inData.indexOf("Y");
  int zMidIndex = inData.indexOf("Z");
  int rzIndex = inData.indexOf("Rz");
  int ryIndex = inData.indexOf("Ry");
  int rxIndex = inData.indexOf("Rx");

  int xEndIndex = inData.indexOf("Ex");
  int yEndIndex = inData.indexOf("Ey");
  int zEndIndex = inData.indexOf("Ez");
  int tStart = inData.indexOf("Tr");
  int SPstart = inData.indexOf("S");
  int AcStart = inData.indexOf("Ac");
  int DcStart = inData.indexOf("Dc");
  int RmStart = inData.indexOf("Rm");
  int WristConStart = inData.indexOf("W");
  int LoopModeStart = inData.indexOf("Lm");

  updatePos();

  float xBeg = xyzuvw_Out[0];
  float yBeg = xyzuvw_Out[1];
  float zBeg = xyzuvw_Out[2];
  float rzBeg = xyzuvw_Out[3];
  float ryBeg = xyzuvw_Out[4];
  float rxBeg = xyzuvw_Out[5];


  float xMid = inData.substring(xMidIndex + 1, yMidIndex).toFloat();
  float yMid = inData.substring(yMidIndex + 1, zMidIndex).toFloat();
  float zMid = inData.substring(zMidIndex + 1, rzIndex).toFloat();

  float rz = inData.substring(rzIndex + 2, ryIndex).toFloat();
  float ry = inData.substring(ryIndex + 2, rxIndex).toFloat();
  float rx = inData.substring(rxIndex + 2, xEndIndex).toFloat();


  float RZvect = rzBeg - rz;
  float RYvect = ryBeg - ry;
  float RXvect = rxBeg - rx;

  float xEnd = inData.substring(xEndIndex + 2, yEndIndex).toFloat();
  float yEnd = inData.substring(yEndIndex + 2, zEndIndex).toFloat();
  float zEnd = inData.substring(zEndIndex + 2, tStart).toFloat();


  xyzuvw_In[6] = inData.substring(tStart + 2, SPstart).toFloat();
  String SpeedType = inData.substring(SPstart + 1, SPstart + 2);
  float SpeedVal = inData.substring(SPstart + 2, AcStart).toFloat();
  float ACCspd = inData.substring(AcStart + 2, DcStart).toFloat();
  float DCCspd = inData.substring(DcStart + 2, RmStart).toFloat();
  float ACCramp = inData.substring(RmStart + 2, WristConStart).toFloat();
  WristCon = inData.substring(WristConStart + 1, LoopModeStart);
  String LoopMode = inData.substring(LoopModeStart + 2);
  parseLoopMode(LoopMode);


  //determine length between each point (lengths of triangle)
  Xvect = xEnd - xMid;
  Yvect = yEnd - yMid;
  Zvect = zEnd - zMid;
  float aDist = pow((pow((Xvect), 2) + pow((Yvect), 2) + pow((Zvect), 2)), .5);
  Xvect = xEnd - xBeg;
  Yvect = yEnd - yBeg;
  Zvect = zEnd - zBeg;
  float bDist = pow((pow((Xvect), 2) + pow((Yvect), 2) + pow((Zvect), 2)), .5);
  Xvect = xMid - xBeg;
  Yvect = yMid - yBeg;
  Zvect = zMid - zBeg;
  float cDist = pow((pow((Xvect), 2) + pow((Yvect), 2) + pow((Zvect), 2)), .5);
  //use lengths between each point (lengths of triangle) to determine radius
  float s = (aDist + bDist + cDist) / 2;
  float Radius = aDist * bDist * cDist / 4 / sqrt(s * (s - aDist) * (s - bDist) * (s - cDist));
  //find barycentric coordinates of triangle (center of triangle)
  float BCx = pow(aDist, 2) * (pow(bDist, 2) + pow(cDist, 2) - pow(aDist, 2));
  float BCy = pow(bDist, 2) * (pow(cDist, 2) + pow(aDist, 2) - pow(bDist, 2));
  float BCz = pow(cDist, 2) * (pow(aDist, 2) + pow(bDist, 2) - pow(cDist, 2));
  //find center coordinates of circle - convert barycentric coordinates to cartesian coordinates - dot product of 3 points and barycentric coordiantes divided by sum of barycentric coordinates
  float Px = ((BCx * xBeg) + (BCy * xMid) + (BCz * xEnd)) / (BCx + BCy + BCz);
  float Py = ((BCx * yBeg) + (BCy * yMid) + (BCz * yEnd)) / (BCx + BCy + BCz);
  float Pz = ((BCx * zBeg) + (BCy * zMid) + (BCz * zEnd)) / (BCx + BCy + BCz);
  //define start vetor
  startVect[0] = (xBeg - Px);
  startVect[1] = (yBeg - Py);
  startVect[2] = (zBeg - Pz);
  //get 3 vectors from center of circle to begining target, mid target and end target then normalize
  float vect_Amag = pow((pow((xBeg - Px), 2) + pow((yBeg - Py), 2) + pow((zBeg - Pz), 2)), .5);
  float vect_Ax = (xBeg - Px) / vect_Amag;
  float vect_Ay = (yBeg - Py) / vect_Amag;
  float vect_Az = (zBeg - Pz) / vect_Amag;
  float vect_Bmag = pow((pow((xMid - Px), 2) + pow((yMid - Py), 2) + pow((zMid - Pz), 2)), .5);
  float vect_Bx = (xMid - Px) / vect_Bmag;
  float vect_By = (yMid - Py) / vect_Bmag;
  float vect_Bz = (zMid - Pz) / vect_Bmag;
  float vect_Cmag = pow((pow((xEnd - Px), 2) + pow((yEnd - Py), 2) + pow((zEnd - Pz), 2)), .5);
  float vect_Cx = (xEnd - Px) / vect_Cmag;
  float vect_Cy = (yEnd - Py) / vect_Cmag;
  float vect_Cz = (zEnd - Pz) / vect_Cmag;
  //get cross product of vectors a & c than apply to axis matrix
  float CrossX = (vect_Ay * vect_Bz) - (vect_Az * vect_By);
  float CrossY = (vect_Az * vect_Bx) - (vect_Ax * vect_Bz);
  float CrossZ = (vect_Ax * vect_By) - (vect_Ay * vect_Bx);
  axis[0] = CrossX / sqrt((CrossX * CrossX) + (CrossY * CrossY) + (CrossZ * CrossZ));
  axis[1] = CrossY / sqrt((CrossX * CrossX) + (CrossY * CrossY) + (CrossZ * CrossZ));
  axis[2] = CrossZ / sqrt((CrossX * CrossX) + (CrossY * CrossY) + (CrossZ * CrossZ));
  //get radian angle between vectors using acos of dot product
  float ABradians = acos((vect_Ax * vect_Bx + vect_Ay * vect_By + vect_Az * vect_Bz) / (sqrt(pow(vect_Ax, 2) + pow(vect_Ay, 2) + pow(vect_Az, 2)) * sqrt(pow(vect_Bx, 2) + pow(vect_By, 2) + pow(vect_Bz, 2))));
  float BCradians = acos((vect_Bx * vect_Cx + vect_By * vect_Cy + vect_Bz * vect_Cz) / (sqrt(pow(vect_Bx, 2) + pow(vect_By, 2) + pow(vect_Bz, 2)) * sqrt(pow(vect_Cx, 2) + pow(vect_Cy, 2) + pow(vect_Cz, 2))));
  //get total degrees of both arcs
  float ABdegrees = degrees(ABradians + BCradians);
  //get arc length and calc way pt gap

  float anglepercent = ABdegrees / 360;
  float circumference = 2 * 3.14159265359 * Radius;
  float lineDist = circumference * anglepercent;
  float wayPts = lineDist / linWayDistSP;

  // Guard degenerate geometry (collinear/coincident points -> NaN/Inf radius) so we
  // never command garbage joint targets.
  if (!isValidResult(Radius) || !isValidResult(wayPts) || wayPts < 1) {
    KinematicError = 1;
    delay(5);
    Serial.println("ER");
    return;
  }

  float wayPerc = 1 / wayPts;
  //cacl way pt angle
  float theta_Deg = (ABdegrees / wayPts);

  //determine steps
  int HighStep = lineDist / .05;
  float ACCStep = HighStep * (ACCspd / 100);
  float NORStep = HighStep * ((100 - ACCspd - DCCspd) / 100);
  float DCCStep = HighStep * (DCCspd / 100);

  //set speed for seconds or mm per sec
  if (SpeedType == "s") {
    speedSP = (SpeedVal * 1000000) * 1.2;
  } else if (SpeedType == "m") {
    speedSP = ((lineDist / SpeedVal) * 1000000) * 1.2;
  }

  //calc step gap for seconds or mm per sec
  if (SpeedType == "s" or SpeedType == "m") {
    float zeroStepGap = speedSP / HighStep;
    float zeroACCstepInc = (zeroStepGap * (100 / ACCramp)) / ACCStep;
    float zeroACCtime = ((ACCStep)*zeroStepGap) + ((ACCStep - 9) * (((ACCStep) * (zeroACCstepInc / 2))));
    float zeroNORtime = NORStep * zeroStepGap;
    float zeroDCCstepInc = (zeroStepGap * (100 / ACCramp)) / DCCStep;
    float zeroDCCtime = ((DCCStep)*zeroStepGap) + ((DCCStep - 9) * (((DCCStep) * (zeroDCCstepInc / 2))));
    float zeroTOTtime = zeroACCtime + zeroNORtime + zeroDCCtime;
    float overclockPerc = speedSP / zeroTOTtime;
    calcStepGap = zeroStepGap * overclockPerc;
    if (calcStepGap <= minSpeedDelay) {
      calcStepGap = minSpeedDelay;
      speedViolation = "1";
    }
  }

  //calc step gap for percentage
  else if (SpeedType == "p") {
    calcStepGap = minSpeedDelay / (SpeedVal / 100);
  }

  //calculate final step increments
  float calcACCstepInc = (calcStepGap * (100 / ACCramp)) / ACCStep;
  float calcDCCstepInc = (calcStepGap * (100 / ACCramp)) / DCCStep;
  float calcACCstartDel = (calcACCstepInc * ACCStep) * 2;
  float calcDCCendDel = (calcDCCstepInc * DCCStep) * 2;


  //calc way pt speeds
  float ACCwayPts = wayPts * (ACCspd / 100);
  float NORwayPts = wayPts * ((100 - ACCspd - DCCspd) / 100);
  float DCCwayPts = wayPts * (DCCspd / 100);

  //calc way inc for lin way steps
  float ACCwayInc = (calcACCstartDel - calcStepGap) / ACCwayPts;
  float DCCwayInc = (calcDCCendDel - calcStepGap) / DCCwayPts;

  //set starting delsy
  if (rndTrue == true) {
    curDelay = rndSpeed;
  } else {
    curDelay = calcACCstartDel;
  }


  //set starting angle first way pt
  float cur_deg = theta_Deg;

  /////////////////////////////////////
  //loop through waypoints
  ////////////////////////////////////

  resetEncoders();

  for (int i = 0; i <= wayPts - 1; i++) {

    theta = radians(cur_deg);
    //use euler rodrigues formula to find rotation vector
    a = cos(theta / 2.0);
    b = -axis[0] * sin(theta / 2.0);
    c = -axis[1] * sin(theta / 2.0);
    d = -axis[2] * sin(theta / 2.0);
    aa = a * a;
    bb = b * b;
    cc = c * c;
    dd = d * d;
    bc = b * c;
    ad = a * d;
    ac = a * c;
    ab = a * b;
    bd = b * d;
    cd = c * d;
    Rotation[0][0] = aa + bb - cc - dd;
    Rotation[0][1] = 2 * (bc + ad);
    Rotation[0][2] = 2 * (bd - ac);
    Rotation[1][0] = 2 * (bc - ad);
    Rotation[1][1] = aa + cc - bb - dd;
    Rotation[1][2] = 2 * (cd + ab);
    Rotation[2][0] = 2 * (bd + ac);
    Rotation[2][1] = 2 * (cd - ab);
    Rotation[2][2] = aa + dd - bb - cc;

    //get product of current rotation and start vector
    DestPt[0] = (Rotation[0][0] * startVect[0]) + (Rotation[0][1] * startVect[1]) + (Rotation[0][2] * startVect[2]);
    DestPt[1] = (Rotation[1][0] * startVect[0]) + (Rotation[1][1] * startVect[1]) + (Rotation[1][2] * startVect[2]);
    DestPt[2] = (Rotation[2][0] * startVect[0]) + (Rotation[2][1] * startVect[1]) + (Rotation[2][2] * startVect[2]);

    ////DELAY CALC/////
    if (rndTrue == true) {
      curDelay = rndSpeed;
    } else if (i <= ACCwayPts) {
      curDelay = curDelay - (ACCwayInc);
    } else if (i >= (wayPts - DCCwayPts)) {
      curDelay = curDelay + (DCCwayInc);
    } else {
      curDelay = calcStepGap;
    }

    //shift way pts back to orignal origin and calc kinematics for way pt movement
    float curWayPerc = wayPerc * i;
    xyzuvw_In[0] = (DestPt[0]) + Px;
    xyzuvw_In[1] = (DestPt[1]) + Py;
    xyzuvw_In[2] = (DestPt[2]) + Pz;
    xyzuvw_In[3] = rzBeg - (RZvect * curWayPerc);
    xyzuvw_In[4] = ryBeg - (RYvect * curWayPerc);
    xyzuvw_In[5] = rxBeg - (RXvect * curWayPerc);


    SolveInverseKinematics();

    //plan the move (arm only; external axes stay put)
    float angle[6] = { JangleOut[0], JangleOut[1], JangleOut[2], JangleOut[3], JangleOut[4], JangleOut[5] };
    TotalAxisFault = planArmMove(angle, stepDif, dir, axisFault);


    //send move command if no axis limit error
    if (TotalAxisFault == 0 && KinematicError == 0) {
      driveMotorsL(abs(stepDif[0]), abs(stepDif[1]), abs(stepDif[2]), abs(stepDif[3]), abs(stepDif[4]), abs(stepDif[5]), abs(stepDif[6]), abs(stepDif[7]), abs(stepDif[8]), dir[0], dir[1], dir[2], dir[3], dir[4], dir[5], dir[6], dir[7], dir[8], curDelay);
    } else if (KinematicError == 1) {
      Alarm = "ER";
      if (splineTrue == false) {
        delay(5);
        Serial.println(Alarm);
      }
    } else {
      Alarm = "EL" + String(axisFault[0]) + String(axisFault[1]) + String(axisFault[2]) + String(axisFault[3]) + String(axisFault[4]) + String(axisFault[5]);
      if (splineTrue == false) {
        delay(5);
        Serial.println(Alarm);
      }
    }

    //increment angle
    cur_deg += theta_Deg;
  }
  checkEncoders();
  rndTrue = false;
  inData = "";  // Clear recieved buffer
  if (splineTrue == false) {
    sendRobotPos();
  }
  ////////MOVE COMPLETE///////////
}

