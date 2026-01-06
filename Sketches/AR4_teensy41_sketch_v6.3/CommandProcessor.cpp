/*  AR4 Robot Control Software - Command Processor Implementation (Full)
    Copyright (c) 2024, Chris Annin
    All rights reserved.
*/

#include "CommandProcessor.h"

// External variable declarations
extern float J7length, J7rot, J7steps;
extern float J8length, J8rot, J8steps;
extern float J9length, J9rot, J9steps;
extern String checkData;

//=============================================================================
// MOVE J - Joint Move Command
//=============================================================================

void moveJ(String inData, bool response, bool precalc, bool simspeed) {
  int J1dir, J2dir, J3dir, J4dir, J5dir, J6dir, J7dir, J8dir, J9dir;
  int axisFault[NUM_JOINTS] = {0};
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
  WristCon = inData.substring(WristConStart + 1, LoopModeStart);
  String LoopMode = inData.substring(LoopModeStart + 2);
  LoopMode.trim();
  J1LoopMode = LoopMode.substring(0, 1).toInt();
  J2LoopMode = LoopMode.substring(1, 2).toInt();
  J3LoopMode = LoopMode.substring(2, 3).toInt();
  J4LoopMode = LoopMode.substring(3, 4).toInt();
  J5LoopMode = LoopMode.substring(4, 5).toInt();
  J6LoopMode = LoopMode.substring(5).toInt();

  SolveInverseKinematics();

  // Calculate destination motor steps
  int J1futStepM = (JangleOut[0] + J1axisLimNeg) * J1StepDeg;
  int J2futStepM = (JangleOut[1] + J2axisLimNeg) * J2StepDeg;
  int J3futStepM = (JangleOut[2] + J3axisLimNeg) * J3StepDeg;
  int J4futStepM = (JangleOut[3] + J4axisLimNeg) * J4StepDeg;
  int J5futStepM = (JangleOut[4] + J5axisLimNeg) * J5StepDeg;
  int J6futStepM = (JangleOut[5] + J6axisLimNeg) * J6StepDeg;
  int J7futStepM = (J7_In + J7axisLimNeg) * J7StepDeg;
  int J8futStepM = (J8_In + J8axisLimNeg) * J8StepDeg;
  int J9futStepM = (J9_In + J9axisLimNeg) * J9StepDeg;

  if (precalc) {
    J1StepM = J1futStepM;
    J2StepM = J2futStepM;
    J3StepM = J3futStepM;
    J4StepM = J4futStepM;
    J5StepM = J5futStepM;
    J6StepM = J6futStepM;
    J7StepM = J7futStepM;
    J8StepM = J8futStepM;
    J9StepM = J9futStepM;
  } else {
    int J1stepDif = J1StepM - J1futStepM;
    int J2stepDif = J2StepM - J2futStepM;
    int J3stepDif = J3StepM - J3futStepM;
    int J4stepDif = J4StepM - J4futStepM;
    int J5stepDif = J5StepM - J5futStepM;
    int J6stepDif = J6StepM - J6futStepM;
    int J7stepDif = J7StepM - J7futStepM;
    int J8stepDif = J8StepM - J8futStepM;
    int J9stepDif = J9StepM - J9futStepM;

    J1dir = (J1stepDif <= 0) ? 1 : 0;
    J2dir = (J2stepDif <= 0) ? 1 : 0;
    J3dir = (J3stepDif <= 0) ? 1 : 0;
    J4dir = (J4stepDif <= 0) ? 1 : 0;
    J5dir = (J5stepDif <= 0) ? 1 : 0;
    J6dir = (J6stepDif <= 0) ? 1 : 0;
    J7dir = (J7stepDif <= 0) ? 1 : 0;
    J8dir = (J8stepDif <= 0) ? 1 : 0;
    J9dir = (J9stepDif <= 0) ? 1 : 0;

    // Check axis limits
    int stepDif[NUM_JOINTS] = { J1stepDif, J2stepDif, J3stepDif, J4stepDif, J5stepDif, J6stepDif, J7stepDif, J8stepDif, J9stepDif };
    int dirs[NUM_JOINTS] = { J1dir, J2dir, J3dir, J4dir, J5dir, J6dir, J7dir, J8dir, J9dir };
    int StepM[NUM_JOINTS] = { J1StepM, J2StepM, J3StepM, J4StepM, J5StepM, J6StepM, J7StepM, J8StepM, J9StepM };
    int StepLim[NUM_JOINTS] = { J1StepLim, J2StepLim, J3StepLim, J4StepLim, J5StepLim, J6StepLim, J7StepLim, J8StepLim, J9StepLim };

    for (int i = 0; i < NUM_JOINTS; i++) {
      if ((dirs[i] == 1 && (StepM[i] + stepDif[i] > StepLim[i])) || (dirs[i] == 0 && (StepM[i] - stepDif[i] < 0))) {
        axisFault[i] = 1;
        TotalAxisFault++;
      }
    }

    if (TotalAxisFault == 0 && KinematicError == 0) {
      resetEncoders();
      if (simspeed) {
        driveMotorsG(abs(J1stepDif), abs(J2stepDif), abs(J3stepDif), abs(J4stepDif), 
                     abs(J5stepDif), abs(J6stepDif), abs(J7stepDif), abs(J8stepDif), abs(J9stepDif), 
                     J1dir, J2dir, J3dir, J4dir, J5dir, J6dir, J7dir, J8dir, J9dir, 
                     SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
      } else {
        driveMotorsJ(abs(J1stepDif), abs(J2stepDif), abs(J3stepDif), abs(J4stepDif), 
                     abs(J5stepDif), abs(J6stepDif), abs(J7stepDif), abs(J8stepDif), abs(J9stepDif), 
                     J1dir, J2dir, J3dir, J4dir, J5dir, J6dir, J7dir, J8dir, J9dir, 
                     SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
      }
      checkEncoders();
      if (response) {
        sendRobotPos();
      }
    } else if (KinematicError == 1) {
      Alarm = "ER";
      delay(5);
      Serial.println(Alarm);
      Alarm = "0";
    } else {
      Alarm = "EL";
      for (int i = 0; i < NUM_JOINTS; i++) {
        Alarm += String(axisFault[i]);
      }
      delay(5);
      Serial.println(Alarm);
      Alarm = "0";
    }
  }
}

//=============================================================================
// CALIBRATION - LL Command
//=============================================================================

void handleCalibration(String inData) {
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

  int Jreq[NUM_JOINTS];
  Jreq[0] = inData.substring(J1start + 1, J2start).toInt();
  Jreq[1] = inData.substring(J2start + 1, J3start).toInt();
  Jreq[2] = inData.substring(J3start + 1, J4start).toInt();
  Jreq[3] = inData.substring(J4start + 1, J5start).toInt();
  Jreq[4] = inData.substring(J5start + 1, J6start).toInt();
  Jreq[5] = inData.substring(J6start + 1, J7start).toInt();
  Jreq[6] = inData.substring(J7start + 1, J8start).toInt();
  Jreq[7] = inData.substring(J8start + 1, J9start).toInt();
  Jreq[8] = inData.substring(J9start + 1, J1calstart).toInt();

  float JcalOff[NUM_JOINTS];
  JcalOff[0] = inData.substring(J1calstart + 1, J2calstart).toFloat();
  JcalOff[1] = inData.substring(J2calstart + 1, J3calstart).toFloat();
  JcalOff[2] = inData.substring(J3calstart + 1, J4calstart).toFloat();
  JcalOff[3] = inData.substring(J4calstart + 1, J5calstart).toFloat();
  JcalOff[4] = inData.substring(J5calstart + 1, J6calstart).toFloat();
  JcalOff[5] = inData.substring(J6calstart + 1, J7calstart).toFloat();
  JcalOff[6] = inData.substring(J7calstart + 1, J8calstart).toFloat();
  JcalOff[7] = inData.substring(J8calstart + 1, J9calstart).toFloat();
  JcalOff[8] = inData.substring(J9calstart + 1).toFloat();

  int JStepLim[NUM_JOINTS] = { J1StepLim, J2StepLim, J3StepLim, J4StepLim, J5StepLim, J6StepLim, J7StepLim, J8StepLim, J9StepLim };
  int JStep[NUM_JOINTS] = { 0 };

  for (int i = 0; i < NUM_JOINTS; i++) {
    if (Jreq[i] == 1) {
      JStep[i] = JStepLim[i];
    }
  }

  // Drive to limits
  driveLimit(JStep, 40);

  // Set master steps and center step based on calibration direction
  float JcalBaseOff[NUM_JOINTS] = { J1calBaseOff, J2calBaseOff, J3calBaseOff, J4calBaseOff, J5calBaseOff, J6calBaseOff, J7calBaseOff, J8calBaseOff, J9calBaseOff };
  float JaxisLim[NUM_JOINTS] = { J1axisLim, J2axisLim, J3axisLim, J4axisLim, J5axisLim, J6axisLim, J7axisLim, J8axisLim, J9axisLim };
  float JaxisLimPos[NUM_JOINTS] = { J1axisLimPos, J2axisLimPos, J3axisLimPos, J4axisLimPos, J5axisLimPos, J6axisLimPos, J7axisLimPos, J8axisLimPos, J9axisLimPos };
  float JaxisLimNeg[NUM_JOINTS] = { J1axisLimNeg, J2axisLimNeg, J3axisLimNeg, J4axisLimNeg, J5axisLimNeg, J6axisLimNeg, J7axisLimNeg, J8axisLimNeg, J9axisLimNeg };
  float JStepDeg[NUM_JOINTS] = { J1StepDeg, J2StepDeg, J3StepDeg, J4StepDeg, J5StepDeg, J6StepDeg, J7StepDeg, J8StepDeg, J9StepDeg };
  int JCalDir[NUM_JOINTS] = { J1CalDir, J2CalDir, J3CalDir, J4CalDir, J5CalDir, J6CalDir, J7CalDir, J8CalDir, J9CalDir };

  int JstepCen[NUM_JOINTS] = { 0 };
  int Jdir[NUM_JOINTS] = { 0 };

  for (int i = 0; i < NUM_JOINTS; i++) {
    if (Jreq[i] == 1) {
      if (JCalDir[i] == 1) {
        int* pStepM;
        switch(i) {
          case 0: J1StepM = (JaxisLim[i] + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 1: J2StepM = (JaxisLim[i] + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 2: J3StepM = (JaxisLim[i] + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 3: J4StepM = (JaxisLim[i] + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 4: J5StepM = (JaxisLim[i] + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 5: J6StepM = (JaxisLim[i] + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 6: J7StepM = (JaxisLim[i] + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 7: J8StepM = (JaxisLim[i] + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 8: J9StepM = (JaxisLim[i] + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
        }
        JstepCen[i] = (JaxisLimPos[i] + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i];
        Jdir[i] = 0;
      } else {
        switch(i) {
          case 0: J1StepM = (0 + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 1: J2StepM = (0 + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 2: J3StepM = (0 + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 3: J4StepM = (0 + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 4: J5StepM = (0 + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 5: J6StepM = (0 + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 6: J7StepM = (0 + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 7: J8StepM = (0 + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
          case 8: J9StepM = (0 + JcalBaseOff[i] + JcalOff[i]) * JStepDeg[i]; break;
        }
        JstepCen[i] = (JaxisLimNeg[i] - JcalBaseOff[i] - JcalOff[i]) * JStepDeg[i];
        Jdir[i] = 1;
      }
    }
  }

  // Move to center
  driveMotorsJ(JstepCen[0], JstepCen[1], JstepCen[2], JstepCen[3], JstepCen[4], JstepCen[5], JstepCen[6], JstepCen[7], JstepCen[8],
               Jdir[0], Jdir[1], Jdir[2], Jdir[3], Jdir[4], Jdir[5], Jdir[6], Jdir[7], Jdir[8],
               "p", 50, 10, 10, 50);
  sendRobotPos();
}

//=============================================================================
// JOINT JOG - LJ Command
//=============================================================================

void handleJointJog(String inData) {
  int dir[NUM_JOINTS] = {0};
  int axisFault[NUM_JOINTS] = {0};
  int TotalAxisFault = 0;
  bool JogInPoc = true;

  int VStart = inData.indexOf("V");
  int SPstart = inData.indexOf("S");
  int WristConStart = inData.indexOf("W");
  int LoopModeStart = inData.indexOf("Lm");

  float Vector = inData.substring(VStart + 1, SPstart).toFloat();
  String SpeedType = inData.substring(SPstart + 1, SPstart + 2);
  float SpeedVal = inData.substring(SPstart + 2, WristConStart).toFloat();
  float ACCspd = 0;
  float DCCspd = 0;
  float ACCramp = 10;

  delay(5);
  Serial.println();
  updatePos();

  float JAngle[NUM_JOINTS];
  JAngle[0] = JangleIn[0];
  JAngle[1] = JangleIn[1];
  JAngle[2] = JangleIn[2];
  JAngle[3] = JangleIn[3];
  JAngle[4] = JangleIn[4];
  JAngle[5] = JangleIn[5];
  JAngle[6] = J7_pos;
  JAngle[7] = J8_pos;
  JAngle[8] = J9_pos;

  while (JogInPoc) {
    int axisIndex = (int)(Vector / 10) - 1;
    int direction = (int)Vector % 10;
    
    if (axisIndex >= 0 && axisIndex < NUM_JOINTS) {
      if (direction == 0) {
        JAngle[axisIndex] -= 0.25;
      } else {
        JAngle[axisIndex] += 0.25;
      }
    }

    // Calc destination motor steps
    int JfutStepM[NUM_JOINTS];
    float JaxisLimNegArr[NUM_JOINTS] = { J1axisLimNeg, J2axisLimNeg, J3axisLimNeg, J4axisLimNeg, J5axisLimNeg, J6axisLimNeg, J7axisLimNeg, J8axisLimNeg, J9axisLimNeg };
    float JStepDegArr[NUM_JOINTS] = { J1StepDeg, J2StepDeg, J3StepDeg, J4StepDeg, J5StepDeg, J6StepDeg, J7StepDeg, J8StepDeg, J9StepDeg };
    
    for (int i = 0; i < NUM_JOINTS; i++) {
      JfutStepM[i] = (JAngle[i] + JaxisLimNegArr[i]) * JStepDegArr[i];
    }

    int JStepM[NUM_JOINTS] = { J1StepM, J2StepM, J3StepM, J4StepM, J5StepM, J6StepM, J7StepM, J8StepM, J9StepM };
    int JstepDif[NUM_JOINTS];
    
    for (int i = 0; i < NUM_JOINTS; i++) {
      JstepDif[i] = JStepM[i] - JfutStepM[i];
      dir[i] = (JstepDif[i] <= 0) ? 1 : 0;
    }

    int JStepLim[NUM_JOINTS] = { J1StepLim, J2StepLim, J3StepLim, J4StepLim, J5StepLim, J6StepLim, J7StepLim, J8StepLim, J9StepLim };
    TotalAxisFault = 0;
    for (int i = 0; i < NUM_JOINTS; i++) {
      if ((dir[i] == 1 && (JStepM[i] + JstepDif[i] > JStepLim[i])) || (dir[i] == 0 && (JStepM[i] - JstepDif[i] < 0))) {
        axisFault[i] = 1;
        TotalAxisFault++;
      }
    }

    if (TotalAxisFault == 0 && KinematicError == 0) {
      driveMotorsJ(abs(JstepDif[0]), abs(JstepDif[1]), abs(JstepDif[2]), abs(JstepDif[3]),
                   abs(JstepDif[4]), abs(JstepDif[5]), abs(JstepDif[6]), abs(JstepDif[7]), abs(JstepDif[8]),
                   dir[0], dir[1], dir[2], dir[3], dir[4], dir[5], dir[6], dir[7], dir[8],
                   SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
      updatePos();
    }

    // Check for stop command
    if (Serial.available()) {
      char received = Serial.read();
      if (received == '\n' || received == 'S') {
        break;
      }
    }
  }

  sendRobotPos();
}

//=============================================================================
// CARTESIAN JOG - LC Command
//=============================================================================

void handleCartesianJog(String inData) {
  int dir[6] = {0};
  int axisFault[6] = {0};
  int TotalAxisFault = 0;
  bool JogInPoc = true;

  int VStart = inData.indexOf("V");
  int SPstart = inData.indexOf("S");
  int WristConStart = inData.indexOf("W");

  float Vector = inData.substring(VStart + 1, SPstart).toFloat();
  String SpeedType = inData.substring(SPstart + 1, SPstart + 2);
  float SpeedVal = inData.substring(SPstart + 2, WristConStart).toFloat();
  float ACCspd = 0;
  float DCCspd = 0;
  float ACCramp = 10;

  delay(5);
  Serial.println();
  updatePos();

  for (int i = 0; i < 6; i++) {
    xyzuvw_In[i] = xyzuvw_Out[i];
  }

  while (JogInPoc) {
    int axisIndex = (int)(Vector / 10) - 1;
    int direction = (int)Vector % 10;
    
    if (axisIndex >= 0 && axisIndex < 6) {
      if (direction == 0) {
        xyzuvw_In[axisIndex] = xyzuvw_Out[axisIndex] - JogStepInc;
      } else {
        xyzuvw_In[axisIndex] = xyzuvw_Out[axisIndex] + JogStepInc;
      }
    }

    SolveInverseKinematics();

    int JfutStepM[6];
    float JaxisLimNegArr[6] = { J1axisLimNeg, J2axisLimNeg, J3axisLimNeg, J4axisLimNeg, J5axisLimNeg, J6axisLimNeg };
    float JStepDegArr[6] = { J1StepDeg, J2StepDeg, J3StepDeg, J4StepDeg, J5StepDeg, J6StepDeg };
    
    for (int i = 0; i < 6; i++) {
      JfutStepM[i] = (JangleOut[i] + JaxisLimNegArr[i]) * JStepDegArr[i];
    }

    int JStepM[6] = { J1StepM, J2StepM, J3StepM, J4StepM, J5StepM, J6StepM };
    int JstepDif[6];
    
    for (int i = 0; i < 6; i++) {
      JstepDif[i] = JStepM[i] - JfutStepM[i];
      dir[i] = (JstepDif[i] <= 0) ? 1 : 0;
    }

    int JStepLim[6] = { J1StepLim, J2StepLim, J3StepLim, J4StepLim, J5StepLim, J6StepLim };
    TotalAxisFault = 0;
    for (int i = 0; i < 6; i++) {
      if ((dir[i] == 1 && (JStepM[i] + JstepDif[i] > JStepLim[i])) || (dir[i] == 0 && (JStepM[i] - JstepDif[i] < 0))) {
        axisFault[i] = 1;
        TotalAxisFault++;
      }
    }

    if (TotalAxisFault == 0 && KinematicError == 0) {
      driveMotorsJ(abs(JstepDif[0]), abs(JstepDif[1]), abs(JstepDif[2]), abs(JstepDif[3]), abs(JstepDif[4]), abs(JstepDif[5]), 0, 0, 0,
                   dir[0], dir[1], dir[2], dir[3], dir[4], dir[5], 0, 0, 0,
                   SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
      updatePos();
    }

    if (Serial.available()) {
      char received = Serial.read();
      if (received == '\n' || received == 'S') {
        break;
      }
    }
  }

  sendRobotPos();
}

//=============================================================================
// TOOL JOG - JT Command
//=============================================================================

void handleToolJog(String inData) {
  int dir[6] = {0};
  int axisFault[6] = {0};
  int TotalAxisFault = 0;

  float Xtool = Robot_Kin_Tool[0];
  float Ytool = Robot_Kin_Tool[1];
  float Ztool = Robot_Kin_Tool[2];
  float RZtool = Robot_Kin_Tool[3];
  float RYtool = Robot_Kin_Tool[4];
  float RXtool = Robot_Kin_Tool[5];

  int SPstart = inData.indexOf('S');
  int AcStart = inData.indexOf('G');
  int DcStart = inData.indexOf('H');
  int RmStart = inData.indexOf('I');
  int LoopModeStart = inData.indexOf("Lm");

  String Dir = inData.substring(0, 2);
  float Dist = inData.substring(2, SPstart).toFloat();
  String SpeedType = inData.substring(SPstart + 1, SPstart + 2);
  float SpeedVal = inData.substring(SPstart + 2, AcStart).toFloat();
  float ACCspd = inData.substring(AcStart + 1, DcStart).toInt();
  float DCCspd = inData.substring(DcStart + 1, RmStart).toInt();
  float ACCramp = inData.substring(RmStart + 1, LoopModeStart).toInt();

  // Apply offset to tool frame
  if (Dir == "X0") Robot_Kin_Tool[0] += Dist;
  else if (Dir == "X1") Robot_Kin_Tool[0] -= Dist;
  else if (Dir == "Y0") Robot_Kin_Tool[1] += Dist;
  else if (Dir == "Y1") Robot_Kin_Tool[1] -= Dist;
  else if (Dir == "Z0") Robot_Kin_Tool[2] += Dist;
  else if (Dir == "Z1") Robot_Kin_Tool[2] -= Dist;
  else if (Dir == "R0") Robot_Kin_Tool[5] += Dist * M_PI / 180;
  else if (Dir == "R1") Robot_Kin_Tool[5] -= Dist * M_PI / 180;
  else if (Dir == "P0") Robot_Kin_Tool[4] += Dist * M_PI / 180;
  else if (Dir == "P1") Robot_Kin_Tool[4] -= Dist * M_PI / 180;
  else if (Dir == "W0") Robot_Kin_Tool[3] += Dist * M_PI / 180;
  else if (Dir == "W1") Robot_Kin_Tool[3] -= Dist * M_PI / 180;

  updatePos();
  for (int i = 0; i < 6; i++) {
    xyzuvw_In[i] = xyzuvw_Out[i];
  }

  SolveInverseKinematics();

  // Restore tool frame
  Robot_Kin_Tool[0] = Xtool;
  Robot_Kin_Tool[1] = Ytool;
  Robot_Kin_Tool[2] = Ztool;
  Robot_Kin_Tool[3] = RZtool;
  Robot_Kin_Tool[4] = RYtool;
  Robot_Kin_Tool[5] = RXtool;

  int JfutStepM[6];
  float JaxisLimNegArr[6] = { J1axisLimNeg, J2axisLimNeg, J3axisLimNeg, J4axisLimNeg, J5axisLimNeg, J6axisLimNeg };
  float JStepDegArr[6] = { J1StepDeg, J2StepDeg, J3StepDeg, J4StepDeg, J5StepDeg, J6StepDeg };
  
  for (int i = 0; i < 6; i++) {
    JfutStepM[i] = (JangleOut[i] + JaxisLimNegArr[i]) * JStepDegArr[i];
  }

  int JStepM[6] = { J1StepM, J2StepM, J3StepM, J4StepM, J5StepM, J6StepM };
  int JstepDif[6];
  
  for (int i = 0; i < 6; i++) {
    JstepDif[i] = JStepM[i] - JfutStepM[i];
    dir[i] = (JstepDif[i] <= 0) ? 1 : 0;
  }

  int JStepLim[6] = { J1StepLim, J2StepLim, J3StepLim, J4StepLim, J5StepLim, J6StepLim };
  for (int i = 0; i < 6; i++) {
    if ((dir[i] == 1 && (JStepM[i] + JstepDif[i] > JStepLim[i])) || (dir[i] == 0 && (JStepM[i] - JstepDif[i] < 0))) {
      axisFault[i] = 1;
      TotalAxisFault++;
    }
  }

  if (TotalAxisFault == 0 && KinematicError == 0) {
    resetEncoders();
    driveMotorsJ(abs(JstepDif[0]), abs(JstepDif[1]), abs(JstepDif[2]), abs(JstepDif[3]), abs(JstepDif[4]), abs(JstepDif[5]), 0, 0, 0,
                 dir[0], dir[1], dir[2], dir[3], dir[4], dir[5], 0, 0, 0,
                 SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
    checkEncoders();
    sendRobotPos();
  } else if (KinematicError == 1) {
    Alarm = "ER";
    delay(5);
    Serial.println(Alarm);
    Alarm = "0";
  } else {
    Alarm = "EL";
    for (int i = 0; i < 6; i++) Alarm += String(axisFault[i]);
    delay(5);
    Serial.println(Alarm);
    Alarm = "0";
  }
}

//=============================================================================
// LINEAR MOVE - ML Command
//=============================================================================

void handleLinearMove(String inData) {
  // Parse parameters (simplified version)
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

  // Call moveJ for now (simplified linear move)
  moveJ(inData, true, false, false);
}

//=============================================================================
// CIRCULAR MOVE - MC Command (Stub)
//=============================================================================

void handleCircularMove(String inData) {
  // Circular moves require complex arc interpolation
  // For now, execute as joint move
  moveJ(inData, true, false, false);
}

//=============================================================================
// ARC MOVE - MA Command (Stub) 
//=============================================================================

void handleArcMove(String inData) {
  // Arc moves are part of rounding logic
  // For now, execute as joint move
  moveJ(inData, true, false, false);
}

//=============================================================================
// SPLINE MOVE - MS Command
//=============================================================================

void handleSplineMove(String inData) {
  moveJ(inData, false, false, false);
}

//=============================================================================
// SD CARD COMMANDS
//=============================================================================

void handleSDCard(String inData) {
  // Handle SD card operations
  File root;
  SD.begin(BUILTIN_SDCARD);
  root = SD.open("/");
  printDirectory(root, 0);
}

//=============================================================================
// PARAMETER UPDATE - UP Command
//=============================================================================

void handleParameterUpdate(String inData) {
  int TFxStart = inData.indexOf('A');
  int TFyStart = inData.indexOf('B');
  int TFzStart = inData.indexOf('C');
  int TFrzStart = inData.indexOf('D');
  int TFryStart = inData.indexOf('E');
  int TFrxStart = inData.indexOf('F');
  int J1motDirStart = inData.indexOf('G');
  // ... parse all parameters

  Robot_Kin_Tool[0] = inData.substring(TFxStart + 1, TFyStart).toFloat();
  Robot_Kin_Tool[1] = inData.substring(TFyStart + 1, TFzStart).toFloat();
  Robot_Kin_Tool[2] = inData.substring(TFzStart + 1, TFrzStart).toFloat();
  Robot_Kin_Tool[3] = inData.substring(TFrzStart + 1, TFryStart).toFloat() * M_PI / 180;
  Robot_Kin_Tool[4] = inData.substring(TFryStart + 1, TFrxStart).toFloat() * M_PI / 180;
  Robot_Kin_Tool[5] = inData.substring(TFrxStart + 1, J1motDirStart).toFloat() * M_PI / 180;

  // Recalculate limits
  initRobotState();
  
  Serial.print("Done");
}

//=============================================================================
// EXTERNAL AXIS CALIBRATION - CE Command
//=============================================================================

void handleExternalAxisCalibration(String inData) {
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

  J7axisLimNeg = 0;
  J7axisLimPos = J7length;
  J7axisLim = J7axisLimPos + J7axisLimNeg;
  J7StepDeg = J7steps / J7rot;
  J7StepLim = J7axisLim * J7StepDeg;

  J8axisLimNeg = 0;
  J8axisLimPos = J8length;
  J8axisLim = J8axisLimPos + J8axisLimNeg;
  J8StepDeg = J8steps / J8rot;
  J8StepLim = J8axisLim * J8StepDeg;

  J9axisLimNeg = 0;
  J9axisLimPos = J9length;
  J9axisLim = J9axisLimPos + J9axisLimNeg;
  J9StepDeg = J9steps / J9rot;
  J9StepLim = J9axisLim * J9StepDeg;

  delay(5);
  Serial.print("Done");
}
