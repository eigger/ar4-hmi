/*  AR4 Robot Control Software - Robot State Implementation
    Copyright (c) 2024, Chris Annin
    All rights reserved.
*/

#include "RobotState.h"
#include "Kinematics.h"

//=============================================================================
// GLOBAL STATE VARIABLES
//=============================================================================

// DH Parameters
float DHparams[6][4] = {
  { 0, 0, 169.77, 0 },
  { -90, -90, 0, 64.2 },
  { 0, 0, 0, 305 },
  { 0, -90, 222.63, 0 },
  { 0, 90, 0, 0 },
  { 180, -90, 41, 0 }
};

// Axis limits (degrees)
float J1axisLimPos = 170;
float J1axisLimNeg = 170;
float J2axisLimPos = 90;
float J2axisLimNeg = 42;
float J3axisLimPos = 52;
float J3axisLimNeg = 89;
float J4axisLimPos = 180;
float J4axisLimNeg = 180;
float J5axisLimPos = 105;
float J5axisLimNeg = 105;
float J6axisLimPos = 180;
float J6axisLimNeg = 180;
float J7axisLimPos = 3450;
float J7axisLimNeg = 0;
float J8axisLimPos = 3450;
float J8axisLimNeg = 0;
float J9axisLimPos = 3450;
float J9axisLimNeg = 0;

// Total axis travel
float J1axisLim = J1axisLimPos + J1axisLimNeg;
float J2axisLim = J2axisLimPos + J2axisLimNeg;
float J3axisLim = J3axisLimPos + J3axisLimNeg;
float J4axisLim = J4axisLimPos + J4axisLimNeg;
float J5axisLim = J5axisLimPos + J5axisLimNeg;
float J6axisLim = J6axisLimPos + J6axisLimNeg;
float J7axisLim = J7axisLimPos + J7axisLimNeg;
float J8axisLim = J8axisLimPos + J8axisLimNeg;
float J9axisLim = J9axisLimPos + J9axisLimNeg;

// Motor configuration
int J1MotDir = 0;
int J2MotDir = 1;
int J3MotDir = 1;
int J4MotDir = 1;
int J5MotDir = 1;
int J6MotDir = 1;
int J7MotDir = 1;
int J8MotDir = 1;
int J9MotDir = 1;

int J1CalDir = 1;
int J2CalDir = 0;
int J3CalDir = 1;
int J4CalDir = 0;
int J5CalDir = 0;
int J6CalDir = 1;
int J7CalDir = 0;
int J8CalDir = 0;
int J9CalDir = 0;

// Motor steps per degree
float J1StepDeg = 88.888;
float J2StepDeg = 111.111;
float J3StepDeg = 111.111;
float J4StepDeg = 99.555;
float J5StepDeg = 43.720;
float J6StepDeg = 44.444;
float J7StepDeg = 14.2857;
float J8StepDeg = 14.2857;
float J9StepDeg = 14.2857;

// Step limits
int J1StepLim = J1axisLim * J1StepDeg;
int J2StepLim = J2axisLim * J2StepDeg;
int J3StepLim = J3axisLim * J3StepDeg;
int J4StepLim = J4axisLim * J4StepDeg;
int J5StepLim = J5axisLim * J5StepDeg;
int J6StepLim = J6axisLim * J6StepDeg;
int J7StepLim = J7axisLim * J7StepDeg;
int J8StepLim = J8axisLim * J8StepDeg;
int J9StepLim = J9axisLim * J9StepDeg;

// Zero step positions
int J1zeroStep = J1axisLimNeg * J1StepDeg;
int J2zeroStep = J2axisLimNeg * J2StepDeg;
int J3zeroStep = J3axisLimNeg * J3StepDeg;
int J4zeroStep = J4axisLimNeg * J4StepDeg;
int J5zeroStep = J5axisLimNeg * J5StepDeg;
int J6zeroStep = J6axisLimNeg * J6StepDeg;
int J7zeroStep = J7axisLimNeg * J7StepDeg;
int J8zeroStep = J8axisLimNeg * J8StepDeg;
int J9zeroStep = J9axisLimNeg * J9StepDeg;

// Current step positions
int J1StepM = J1zeroStep;
int J2StepM = J2zeroStep;
int J3StepM = J3zeroStep;
int J4StepM = J4zeroStep;
int J5StepM = J5zeroStep;
int J6StepM = J6zeroStep;
int J7StepM = J7zeroStep;
int J8StepM = J8zeroStep;
int J9StepM = J9zeroStep;

// Calibration offsets
float J1calBaseOff = -1;
float J2calBaseOff = 1.5;
float J3calBaseOff = 4.1;
float J4calBaseOff = -2;
float J5calBaseOff = 3.1;
float J6calBaseOff = -.5;
float J7calBaseOff = 0;
float J8calBaseOff = 0;
float J9calBaseOff = 0;

// Encoder multipliers
float J1encMult = 10;
float J2encMult = 10;
float J3encMult = 10;
float J4encMult = 10;
float J5encMult = 5;
float J6encMult = 10;
int encOffset = 50;

// Speed constants
float minSpeedDelay = 200;
float maxMMperSec = 192;
float linWayDistSP = 1;
float JogStepInc = .5;

// Encoders
Encoder J1encPos(14, 15);
Encoder J2encPos(17, 16);
Encoder J3encPos(19, 18);
Encoder J4encPos(20, 21);
Encoder J5encPos(23, 22);
Encoder J6encPos(24, 25);

// Joint angles
float JangleIn[ROBOT_nDOFs] = {0};
float JangleOut[ROBOT_nDOFs] = {0};
float joints_estimate[ROBOT_nDOFs] = {0};
float SolutionMatrix[ROBOT_nDOFs][4] = {0};

// Cartesian positions
float xyzuvw_In[ROBOT_nDOFs] = {0};
float xyzuvw_Out[ROBOT_nDOFs] = {0};
float xyzuvw_Temp[ROBOT_nDOFs] = {0};

// External axis
float J7_pos = 0;
float J8_pos = 0;
float J9_pos = 0;
float J7_In = 0;
float J8_In = 0;
float J9_In = 0;

// Loop modes
int J1LoopMode = 0;
int J2LoopMode = 0;
int J3LoopMode = 0;
int J4LoopMode = 0;
int J5LoopMode = 0;
int J6LoopMode = 0;

// Collision detection
int J1collisionTrue = 0;
int J2collisionTrue = 0;
int J3collisionTrue = 0;
int J4collisionTrue = 0;
int J5collisionTrue = 0;
int J6collisionTrue = 0;
int TotalCollision = 0;
int KinematicError = 0;

// Encoder steps
int J1EncSteps = 0;
int J2EncSteps = 0;
int J3EncSteps = 0;
int J4EncSteps = 0;
int J5EncSteps = 0;
int J6EncSteps = 0;

// Status flags
String Alarm = "0";
String speedViolation = "0";
String debug = "";
String flag = "";
String WristCon;
bool estopActive = false;

// Rounding state
float rndArcStart[6] = {0};
float rndArcMid[6] = {0};
float rndArcEnd[6] = {0};
float rndCalcCen[6] = {0};
String rndData;
bool rndTrue = false;
float rndSpeed = 0;
bool splineTrue = false;
bool splineEndReceived = false;

//=============================================================================
// FUNCTION IMPLEMENTATIONS
//=============================================================================

void initRobotState() {
  // Recalculate axis limits
  J1axisLim = J1axisLimPos + J1axisLimNeg;
  J2axisLim = J2axisLimPos + J2axisLimNeg;
  J3axisLim = J3axisLimPos + J3axisLimNeg;
  J4axisLim = J4axisLimPos + J4axisLimNeg;
  J5axisLim = J5axisLimPos + J5axisLimNeg;
  J6axisLim = J6axisLimPos + J6axisLimNeg;
  
  // Recalculate step limits
  J1StepLim = J1axisLim * J1StepDeg;
  J2StepLim = J2axisLim * J2StepDeg;
  J3StepLim = J3axisLim * J3StepDeg;
  J4StepLim = J4axisLim * J4StepDeg;
  J5StepLim = J5axisLim * J5StepDeg;
  J6StepLim = J6axisLim * J6StepDeg;
  
  // Recalculate zero step positions
  J1zeroStep = J1axisLimNeg * J1StepDeg;
  J2zeroStep = J2axisLimNeg * J2StepDeg;
  J3zeroStep = J3axisLimNeg * J3StepDeg;
  J4zeroStep = J4axisLimNeg * J4StepDeg;
  J5zeroStep = J5axisLimNeg * J5StepDeg;
  J6zeroStep = J6axisLimNeg * J6StepDeg;
}

void updatePos() {
  JangleIn[0] = (J1StepM - J1zeroStep) / J1StepDeg;
  JangleIn[1] = (J2StepM - J2zeroStep) / J2StepDeg;
  JangleIn[2] = (J3StepM - J3zeroStep) / J3StepDeg;
  JangleIn[3] = (J4StepM - J4zeroStep) / J4StepDeg;
  JangleIn[4] = (J5StepM - J5zeroStep) / J5StepDeg;
  JangleIn[5] = (J6StepM - J6zeroStep) / J6StepDeg;

  J7_pos = (J7StepM - J7zeroStep) / J7StepDeg;
  J8_pos = (J8StepM - J8zeroStep) / J8StepDeg;
  J9_pos = (J9StepM - J9zeroStep) / J9StepDeg;

  SolveFowardKinematics();
}

void sendRobotPos() {
  updatePos();
  
  String sendPos = "A" + String(JangleIn[0], 3) + "B" + String(JangleIn[1], 3) + 
                   "C" + String(JangleIn[2], 3) + "D" + String(JangleIn[3], 3) + 
                   "E" + String(JangleIn[4], 3) + "F" + String(JangleIn[5], 3) + 
                   "G" + String(xyzuvw_Out[0], 3) + "H" + String(xyzuvw_Out[1], 3) + 
                   "I" + String(xyzuvw_Out[2], 3) + "J" + String(xyzuvw_Out[3], 3) + 
                   "K" + String(xyzuvw_Out[4], 3) + "L" + String(xyzuvw_Out[5], 3) + 
                   "M" + speedViolation + "N" + debug + "O" + flag + 
                   "P" + J7_pos + "Q" + J8_pos + "R" + J9_pos;
  delay(5);
  Serial.println(sendPos);
  speedViolation = "0";
  flag = "";
}

void sendRobotPosSpline() {
  updatePos();
  
  String sendPos = "A" + String(JangleIn[0], 3) + "B" + String(JangleIn[1], 3) + 
                   "C" + String(JangleIn[2], 3) + "D" + String(JangleIn[3], 3) + 
                   "E" + String(JangleIn[4], 3) + "F" + String(JangleIn[5], 3) + 
                   "G" + String(xyzuvw_Out[0], 3) + "H" + String(xyzuvw_Out[1], 3) + 
                   "I" + String(xyzuvw_Out[2], 3) + "J" + String(xyzuvw_Out[3], 3) + 
                   "K" + String(xyzuvw_Out[4], 3) + "L" + String(xyzuvw_Out[5], 3) + 
                   "M" + speedViolation + "N" + debug + "O" + flag + 
                   "P" + J7_pos + "Q" + J8_pos + "R" + J9_pos;
  delay(5);
  Serial.println(sendPos);
  speedViolation = "0";
}

void correctRobotPos() {
  J1StepM = J1encPos.read() / J1encMult;
  J2StepM = J2encPos.read() / J2encMult;
  J3StepM = J3encPos.read() / J3encMult;
  J4StepM = J4encPos.read() / J4encMult;
  J5StepM = J5encPos.read() / J5encMult;
  J6StepM = J6encPos.read() / J6encMult;

  JangleIn[0] = (J1StepM - J1zeroStep) / J1StepDeg;
  JangleIn[1] = (J2StepM - J2zeroStep) / J2StepDeg;
  JangleIn[2] = (J3StepM - J3zeroStep) / J3StepDeg;
  JangleIn[3] = (J4StepM - J4zeroStep) / J4StepDeg;
  JangleIn[4] = (J5StepM - J5zeroStep) / J5StepDeg;
  JangleIn[5] = (J6StepM - J6zeroStep) / J6StepDeg;

  SolveFowardKinematics();

  String sendPos = "A" + String(JangleIn[0], 3) + "B" + String(JangleIn[1], 3) + 
                   "C" + String(JangleIn[2], 3) + "D" + String(JangleIn[3], 3) + 
                   "E" + String(JangleIn[4], 3) + "F" + String(JangleIn[5], 3) + 
                   "G" + String(xyzuvw_Out[0], 3) + "H" + String(xyzuvw_Out[1], 3) + 
                   "I" + String(xyzuvw_Out[2], 3) + "J" + String(xyzuvw_Out[3], 3) + 
                   "K" + String(xyzuvw_Out[4], 3) + "L" + String(xyzuvw_Out[5], 3) + 
                   "M" + speedViolation + "N" + debug + "O" + flag + 
                   "P" + J7_pos + "Q" + J8_pos + "R" + J9_pos;
  delay(5);
  Serial.println(sendPos);
  speedViolation = "0";
  flag = "";
}

void resetEncoders() {
  J1collisionTrue = 0;
  J2collisionTrue = 0;
  J3collisionTrue = 0;
  J4collisionTrue = 0;
  J5collisionTrue = 0;
  J6collisionTrue = 0;

  J1encPos.write(J1StepM * J1encMult);
  J2encPos.write(J2StepM * J2encMult);
  J3encPos.write(J3StepM * J3encMult);
  J4encPos.write(J4StepM * J4encMult);
  J5encPos.write(J5StepM * J5encMult);
  J6encPos.write(J6StepM * J6encMult);
}

void checkEncoders() {
  J1EncSteps = J1encPos.read() / J1encMult;
  J2EncSteps = J2encPos.read() / J2encMult;
  J3EncSteps = J3encPos.read() / J3encMult;
  J4EncSteps = J4encPos.read() / J4encMult;
  J5EncSteps = J5encPos.read() / J5encMult;
  J6EncSteps = J6encPos.read() / J6encMult;

  if (abs((J1EncSteps - J1StepM)) >= encOffset) {
    if (J1LoopMode == 0) {
      J1collisionTrue = 1;
      J1StepM = J1encPos.read() / J1encMult;
    }
  }
  if (abs((J2EncSteps - J2StepM)) >= encOffset) {
    if (J2LoopMode == 0) {
      J2collisionTrue = 1;
      J2StepM = J2encPos.read() / J2encMult;
    }
  }
  if (abs((J3EncSteps - J3StepM)) >= encOffset) {
    if (J3LoopMode == 0) {
      J3collisionTrue = 1;
      J3StepM = J3encPos.read() / J3encMult;
    }
  }
  if (abs((J4EncSteps - J4StepM)) >= encOffset) {
    if (J4LoopMode == 0) {
      J4collisionTrue = 1;
      J4StepM = J4encPos.read() / J4encMult;
    }
  }
  if (abs((J5EncSteps - J5StepM)) >= encOffset) {
    if (J5LoopMode == 0) {
      J5collisionTrue = 1;
      J5StepM = J5encPos.read() / J5encMult;
    }
  }
  if (abs((J6EncSteps - J6StepM)) >= encOffset) {
    if (J6LoopMode == 0) {
      J6collisionTrue = 1;
      J6StepM = J6encPos.read() / J6encMult;
    }
  }

  TotalCollision = J1collisionTrue + J2collisionTrue + J3collisionTrue + 
                   J4collisionTrue + J5collisionTrue + J6collisionTrue;
  if (TotalCollision > 0) {
    flag = "EC" + String(J1collisionTrue) + String(J2collisionTrue) + 
           String(J3collisionTrue) + String(J4collisionTrue) + 
           String(J5collisionTrue) + String(J6collisionTrue);
  }
}

void getStepMonitors(int stepM[9]) {
  stepM[0] = J1StepM;
  stepM[1] = J2StepM;
  stepM[2] = J3StepM;
  stepM[3] = J4StepM;
  stepM[4] = J5StepM;
  stepM[5] = J6StepM;
  stepM[6] = J7StepM;
  stepM[7] = J8StepM;
  stepM[8] = J9StepM;
}

void setStepMonitors(const int stepM[9]) {
  J1StepM = stepM[0];
  J2StepM = stepM[1];
  J3StepM = stepM[2];
  J4StepM = stepM[3];
  J5StepM = stepM[4];
  J6StepM = stepM[5];
  J7StepM = stepM[6];
  J8StepM = stepM[7];
  J9StepM = stepM[8];
}
