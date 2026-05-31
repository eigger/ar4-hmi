// Motor control: position reporting, encoder checks, step generation and moveJ.
// (Part of the AR4 sketch - see AR4_config.h for shared declarations.)

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//CALCULATE POSITIONS
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

void sendRobotPos() {

  updatePos();

  String sendPos = "A" + String(JangleIn[0], 3) + "B" + String(JangleIn[1], 3) + "C" + String(JangleIn[2], 3) + "D" + String(JangleIn[3], 3) + "E" + String(JangleIn[4], 3) + "F" + String(JangleIn[5], 3) + "G" + String(xyzuvw_Out[0], 3) + "H" + String(xyzuvw_Out[1], 3) + "I" + String(xyzuvw_Out[2], 3) + "J" + String(xyzuvw_Out[3], 3) + "K" + String(xyzuvw_Out[4], 3) + "L" + String(xyzuvw_Out[5], 3) + "M" + speedViolation + "N" + debug + "O" + flag + "P" + J7_pos + "Q" + J8_pos + "R" + J9_pos;
  delay(5);
  Serial.println(sendPos);
  speedViolation = "0";
  flag = "";
}

void sendRobotPosSpline() {

  updatePos();

  String sendPos = "A" + String(JangleIn[0], 3) + "B" + String(JangleIn[1], 3) + "C" + String(JangleIn[2], 3) + "D" + String(JangleIn[3], 3) + "E" + String(JangleIn[4], 3) + "F" + String(JangleIn[5], 3) + "G" + String(xyzuvw_Out[0], 3) + "H" + String(xyzuvw_Out[1], 3) + "I" + String(xyzuvw_Out[2], 3) + "J" + String(xyzuvw_Out[3], 3) + "K" + String(xyzuvw_Out[4], 3) + "L" + String(xyzuvw_Out[5], 3) + "M" + speedViolation + "N" + debug + "O" + flag + "P" + J7_pos + "Q" + J8_pos + "R" + J9_pos;
  delay(5);
  Serial.println(sendPos);
  speedViolation = "0";
}

void updatePos() {

  JangleIn[0] = (jointStepM[0] - jointZeroStep[0]) / jointStepDeg[0];
  JangleIn[1] = (jointStepM[1] - jointZeroStep[1]) / jointStepDeg[1];
  JangleIn[2] = (jointStepM[2] - jointZeroStep[2]) / jointStepDeg[2];
  JangleIn[3] = (jointStepM[3] - jointZeroStep[3]) / jointStepDeg[3];
  JangleIn[4] = (jointStepM[4] - jointZeroStep[4]) / jointStepDeg[4];
  JangleIn[5] = (jointStepM[5] - jointZeroStep[5]) / jointStepDeg[5];

  J7_pos = (jointStepM[6] - jointZeroStep[6]) / jointStepDeg[6];
  J8_pos = (jointStepM[7] - jointZeroStep[7]) / jointStepDeg[7];
  J9_pos = (jointStepM[8] - jointZeroStep[8]) / jointStepDeg[8];

  SolveFowardKinematics();
}



void correctRobotPos() {

  jointStepM[0] = J1encPos.read() / jointEncMult[0];
  jointStepM[1] = J2encPos.read() / jointEncMult[1];
  jointStepM[2] = J3encPos.read() / jointEncMult[2];
  jointStepM[3] = J4encPos.read() / jointEncMult[3];
  jointStepM[4] = J5encPos.read() / jointEncMult[4];
  jointStepM[5] = J6encPos.read() / jointEncMult[5];

  JangleIn[0] = (jointStepM[0] - jointZeroStep[0]) / jointStepDeg[0];
  JangleIn[1] = (jointStepM[1] - jointZeroStep[1]) / jointStepDeg[1];
  JangleIn[2] = (jointStepM[2] - jointZeroStep[2]) / jointStepDeg[2];
  JangleIn[3] = (jointStepM[3] - jointZeroStep[3]) / jointStepDeg[3];
  JangleIn[4] = (jointStepM[4] - jointZeroStep[4]) / jointStepDeg[4];
  JangleIn[5] = (jointStepM[5] - jointZeroStep[5]) / jointStepDeg[5];


  SolveFowardKinematics();

  String sendPos = "A" + String(JangleIn[0], 3) + "B" + String(JangleIn[1], 3) + "C" + String(JangleIn[2], 3) + "D" + String(JangleIn[3], 3) + "E" + String(JangleIn[4], 3) + "F" + String(JangleIn[5], 3) + "G" + String(xyzuvw_Out[0], 3) + "H" + String(xyzuvw_Out[1], 3) + "I" + String(xyzuvw_Out[2], 3) + "J" + String(xyzuvw_Out[3], 3) + "K" + String(xyzuvw_Out[4], 3) + "L" + String(xyzuvw_Out[5], 3) + "M" + speedViolation + "N" + debug + "O" + flag + "P" + J7_pos + "Q" + J8_pos + "R" + J9_pos;
  delay(5);
  Serial.println(sendPos);
  speedViolation = "0";
  flag = "";
}


/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//DRIVE LIMIT
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

void driveLimit(const int steps[], float SpeedVal) {

  const unsigned long DEBOUNCE_US = 3000;          // limit switch HIGH must be stable this long (approach)
  const unsigned long RELEASE_DEBOUNCE_US = 3000;  // limit switch LOW must be stable this long (back-off)
  unsigned long firstHighUs[numJoints] = { 0 };
  // Same % formula as moveJ (percentage mode): larger gap = slower steps
  int approachGap = (int)(minSpeedDelay / (SpeedVal / 100.0f));
  int backoffGap = (int)(minSpeedDelay / (HOMING_BACKOFF_SPEED_PCT / 100.0f));
  int approachDir[numJoints];
  int backoffDir[numJoints];

  // Define arrays for calibration directions, motor directions, and direction pins

  // Define arrays for the current state, calibration pins, step pins, steps, completion status, and steps done
  int curState[numJoints];
  int stepsDone[numJoints] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };
  int complete[numJoints] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };
  int triggered[numJoints] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };  // 1 only if the switch was actually hit

  // Set the approach direction (drive toward the limit switch)
  for (int i = 0; i < numJoints; i++) {
    if ((jointCalDir[i] == 1 && jointMotDir[i] == 1) || (jointCalDir[i] == 0 && jointMotDir[i] == 0)) {
      digitalWrite(jointDirPin[i], HIGH);
    } else {
      digitalWrite(jointDirPin[i], LOW);
    }
    approachDir[i] = jointCalDir[i];
    backoffDir[i] = (jointCalDir[i] == 1) ? 0 : 1;
  }

  for (int i = 0; i < numJoints; i++) {
    // Set complete if joint was not sent a limit value
    if (steps[i] == 0) {
      complete[i] = 1;
    }
  }

  //----- PHASE 1: drive toward the limit switch until it triggers (or steps run out) -----
  int DriveLimInProc = 1;
  while (DriveLimInProc == 1 && estopActive == false) {

    for (int i = 0; i < numJoints; i++) {
      // Evaluate each joint
      curState[i] = digitalRead(jointCalPin[i]);

      // Debounced: set complete only if HIGH is stable for DEBOUNCE_US
      if (curState[i] == HIGH) {
        if (firstHighUs[i] == 0) firstHighUs[i] = micros();
        if ((micros() - firstHighUs[i]) >= DEBOUNCE_US) {
          complete[i] = 1;
          triggered[i] = 1;  // reached the switch -> eligible for back-off
        }
      } else {
        firstHighUs[i] = 0;  // reset if it ever goes LOW again
      }

      // Step only while switch is LOW to avoid over-driving into the switch.
      if (stepsDone[i] < steps[i] && complete[i] == 0 && curState[i] == LOW) {
        digitalWrite(jointStepPin[i], HIGH);
        delayMicroseconds(approachGap);
        digitalWrite(jointStepPin[i], LOW);
        stepsDone[i]++;
        if (approachDir[i] == 0) {
          jointStepM[i]--;
        } else {
          jointStepM[i]++;
        }
      } else if (stepsDone[i] >= steps[i]) {
        // Steps exceeded, sensor never triggered – consider it failed
        complete[i] = 1;
      }
    }

    // Check if all joints are complete
    int allComplete = 1;
    for (int i = 0; i < numJoints; i++) {
      if (complete[i] == 0) {
        allComplete = 0;
        break;
      }
    }

    if (allComplete == 1) {
      DriveLimInProc = 0;
    }

    // Delay before restarting the loop
    delayMicroseconds(100);
  }

  //----- PHASE 2: slowly back off until the switch releases; that release edge is home -----
  unsigned long firstLowUs[numJoints] = { 0 };
  int released[numJoints] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };
  int backoffDone[numJoints] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };

  // Reverse direction for the joints that actually hit their switch; the rest are skipped.
  for (int i = 0; i < numJoints; i++) {
    if (!triggered[i]) {
      released[i] = 1;  // never hit the switch -> nothing to back off from
      continue;
    }
    if ((jointCalDir[i] == 1 && jointMotDir[i] == 1) || (jointCalDir[i] == 0 && jointMotDir[i] == 0)) {
      digitalWrite(jointDirPin[i], LOW);  // opposite of the approach direction
    } else {
      digitalWrite(jointDirPin[i], HIGH);
    }
  }
  delayMicroseconds(20);  // let the direction lines settle

  int BackOffInProc = 1;
  while (BackOffInProc == 1 && estopActive == false) {

    for (int i = 0; i < numJoints; i++) {
      if (released[i]) {
        continue;
      }

      curState[i] = digitalRead(jointCalPin[i]);

      if (curState[i] == LOW) {
        // Switch let go: confirm it stays LOW for RELEASE_DEBOUNCE_US, then stop here (home).
        if (firstLowUs[i] == 0) firstLowUs[i] = micros();
        if ((micros() - firstLowUs[i]) >= RELEASE_DEBOUNCE_US) {
          released[i] = 1;
        }
      } else {
        // Still pressed: keep backing off slowly.
        firstLowUs[i] = 0;
        digitalWrite(jointStepPin[i], HIGH);
        delayMicroseconds(backoffGap);
        digitalWrite(jointStepPin[i], LOW);
        backoffDone[i]++;
        if (backoffDir[i] == 0) {
          jointStepM[i]--;
        } else {
          jointStepM[i]++;
        }
        // Safety: never back off further than we approached (guards a stuck switch).
        if (backoffDone[i] >= stepsDone[i] && stepsDone[i] > 0) {
          released[i] = 1;
        }
      }
    }

    int allReleased = 1;
    for (int i = 0; i < numJoints; i++) {
      if (released[i] == 0) {
        allReleased = 0;
        break;
      }
    }

    if (allReleased == 1) {
      BackOffInProc = 0;
    }

    delayMicroseconds(100);
  }
}

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//CHECK ENCODERS
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


void resetEncoders() {

  jointCollision[0] = 0;
  jointCollision[1] = 0;
  jointCollision[2] = 0;
  jointCollision[3] = 0;
  jointCollision[4] = 0;
  jointCollision[5] = 0;

  //set encoders to current position
  J1encPos.write(jointStepM[0] * jointEncMult[0]);
  J2encPos.write(jointStepM[1] * jointEncMult[1]);
  J3encPos.write(jointStepM[2] * jointEncMult[2]);
  J4encPos.write(jointStepM[3] * jointEncMult[3]);
  J5encPos.write(jointStepM[4] * jointEncMult[4]);
  J6encPos.write(jointStepM[5] * jointEncMult[5]);
  //delayMicroseconds(5);
}

void checkEncoders() {
  //read encoders
  jointEncSteps[0] = J1encPos.read() / jointEncMult[0];
  jointEncSteps[1] = J2encPos.read() / jointEncMult[1];
  jointEncSteps[2] = J3encPos.read() / jointEncMult[2];
  jointEncSteps[3] = J4encPos.read() / jointEncMult[3];
  jointEncSteps[4] = J5encPos.read() / jointEncMult[4];
  jointEncSteps[5] = J6encPos.read() / jointEncMult[5];

  if (abs((jointEncSteps[0] - jointStepM[0])) >= encOffset) {
    if (jointLoopMode[0] == 0) {
      jointCollision[0] = 1;
      jointStepM[0] = J1encPos.read() / jointEncMult[0];
    }
  }
  if (abs((jointEncSteps[1] - jointStepM[1])) >= encOffset) {
    if (jointLoopMode[1] == 0) {
      jointCollision[1] = 1;
      jointStepM[1] = J2encPos.read() / jointEncMult[1];
    }
  }
  if (abs((jointEncSteps[2] - jointStepM[2])) >= encOffset) {
    if (jointLoopMode[2] == 0) {
      jointCollision[2] = 1;
      jointStepM[2] = J3encPos.read() / jointEncMult[2];
    }
  }
  if (abs((jointEncSteps[3] - jointStepM[3])) >= encOffset) {
    if (jointLoopMode[3] == 0) {
      jointCollision[3] = 1;
      jointStepM[3] = J4encPos.read() / jointEncMult[3];
    }
  }
  if (abs((jointEncSteps[4] - jointStepM[4])) >= encOffset) {
    if (jointLoopMode[4] == 0) {
      jointCollision[4] = 1;
      jointStepM[4] = J5encPos.read() / jointEncMult[4];
    }
  }
  if (abs((jointEncSteps[5] - jointStepM[5])) >= encOffset) {
    if (jointLoopMode[5] == 0) {
      jointCollision[5] = 1;
      jointStepM[5] = J6encPos.read() / jointEncMult[5];
    }
  }

  TotalCollision = jointCollision[0] + jointCollision[1] + jointCollision[2] + jointCollision[3] + jointCollision[4] + jointCollision[5];
  if (TotalCollision > 0) {
    flag = "EC" + String(jointCollision[0]) + String(jointCollision[1]) + String(jointCollision[2]) + String(jointCollision[3]) + String(jointCollision[4]) + String(jointCollision[5]);
  }
}


/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//DRIVE MOTORS J
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

void driveMotorsJ(int J1step, int J2step, int J3step, int J4step, int J5step, int J6step, int J7step, int J8step, int J9step,
                  int J1dir, int J2dir, int J3dir, int J4dir, int J5dir, int J6dir, int J7dir, int J8dir, int J9dir,
                  String SpeedType, float SpeedVal, float ACCspd, float DCCspd, float ACCramp) {
  // Array of steps and directions
  int steps[9] = { J1step, J2step, J3step, J4step, J5step, J6step, J7step, J8step, J9step };
  int dirs[9] = { J1dir, J2dir, J3dir, J4dir, J5dir, J6dir, J7dir, J8dir, J9dir };

  // Array of active joints, current steps, PE, SE, LO, and their current states
  int active[9] = { 0 };
  int cur[9] = { 0 };
  int PE[9] = { 0 }, SE_1[9] = { 0 }, SE_2[9] = { 0 }, LO_1[9] = { 0 }, LO_2[9] = { 0 };
  int PEcur[9] = { 0 }, SE_1cur[9] = { 0 }, SE_2cur[9] = { 0 };

  // Array of step and direction pins

  // Initialize step monitors

  int HighStep = steps[0];
  int Jactive = 0;

  // FIND HIGHEST STEP
  for (int i = 1; i < 9; i++) {
    if (steps[i] > HighStep) {
      HighStep = steps[i];
    }
    if (steps[i] >= 1) {
      active[i] = 1;
      Jactive++;
    }
  }

  // SET DIRECTIONS
  for (int i = 0; i < 9; i++) {
    if (dirs[i] == jointMotDir[i]) {
      digitalWrite(jointDirPin[i], HIGH);
    } else {
      digitalWrite(jointDirPin[i], LOW);
    }
  }

  delayMicroseconds(15);

  /////CALC SPEEDS//////
  float calcStepGap = minSpeedDelay;  // cruise delay (µs between highStep ticks)
  float speedSP;                       // target total time in µs for the move
  float stepDelay;

  // DETERMINE STEPS
  float ACCStep = HighStep * (ACCspd / 100.0f);
  float DCCStep = HighStep * (DCCspd / 100.0f);
  float NORStep = HighStep - ACCStep - DCCStep;

  // SET SPEED FOR SECONDS OR MM PER SEC
  if (SpeedType == "s") {
    speedSP = (SpeedVal * 1000000.0f) * 1.0f;
  } else if (SpeedType == "m") {
    float lineDist = pow(pow(xyzuvw_In[0] - xyzuvw_Out[0], 2) + pow(xyzuvw_In[1] - xyzuvw_Out[1], 2) + pow(xyzuvw_In[2] - xyzuvw_Out[2], 2), 0.5f);
    speedSP = ((lineDist / SpeedVal) * 1000000.0f) * 1.0f;
  }

  // fixed ramp factors (start/end slower than cruise)
  if(ACCramp < 10){
    ACCramp = 10;
  }
  const float k_acc = ACCramp / 10;
  const float k_dec = ACCramp / 10;

  if (SpeedType == "s" || SpeedType == "m") {
    // Solve cruise delay so total time matches speedSP.
    //
    // Total time T for a trapezoid (linear accel/decel):
    // T = ACCStep * (start+cruise)/2 + NORStep * (cruise) + DCCStep * (cruise+end)/2
    // Let start = k_acc * cruise, end = k_dec * cruise => solve for cruise:
    //
    // T = cruise * [ NORStep + (ACCStep*(1+k_acc) + DCCStep*(1+k_dec))/2 ]
    //
    float denom = NORStep + (ACCStep * (1.0f + k_acc) + DCCStep * (1.0f + k_dec)) * 0.5f;

    if (denom <= 0.0f) {
      // Fallback to constant speed if accel+decel consume everything
      calcStepGap = speedSP / max(HighStep, 1.0f);
    } else {
      calcStepGap = speedSP / denom;
    }

    if (calcStepGap < minSpeedDelay) {
      calcStepGap = minSpeedDelay;
      speedViolation = "1";
    }
  } else if (SpeedType == "p") {
    // Percentage mode unchanged
    calcStepGap = minSpeedDelay / (SpeedVal / 100.0f);
  }

  // With cruise known, define start/end delays and per-step increments
  float startDelay = calcStepGap * k_acc;  // slower than cruise
  float endDelay = calcStepGap * k_dec;    // slower than cruise

  // Linear ramp decrements/increments per step
  float calcACCstepInc = (ACCStep > 0.0f) ? (startDelay - calcStepGap) / ACCStep : 0.0f;  // subtract each step
  float calcDCCstepInc = (DCCStep > 0.0f) ? (endDelay - calcStepGap) / DCCStep : 0.0f;    // add each step

  // Start at the slow end of accel (or keep rounding behavior)
  float calcACCstartDel = startDelay;
  float curDelay = (rndTrue == true) ? rndSpeed : calcACCstartDel;
  rndTrue = false;

  ///// DRIVE MOTORS /////
  unsigned long moveStart = micros();
  int highStepCur = 0;

  while ((cur[0] < steps[0] || cur[1] < steps[1] || cur[2] < steps[2] || cur[3] < steps[3] || cur[4] < steps[4] || cur[5] < steps[5] || cur[6] < steps[6] || cur[7] < steps[7] || cur[8] < steps[8]) && estopActive == false) {

    ////DELAY CALC/////
    if (highStepCur <= ACCStep) {
      // During accel, move from startDelay down to cruise
      curDelay -= calcACCstepInc;  // since calcACCstepInc = (start - cruise)/ACCStep > 0
    } else if (highStepCur >= (HighStep - DCCStep)) {
      // During decel, move from cruise up to endDelay
      curDelay += calcDCCstepInc;  // since calcDCCstepInc = (end - cruise)/DCCStep > 0
    } else {
      curDelay = calcStepGap;  // cruise
    }

    float distDelay = 30;
    float disDelayCur = 0;

    for (int i = 0; i < 9; i++) {
      if (cur[i] < steps[i]) {
        PE[i] = (HighStep / steps[i]);
        LO_1[i] = (HighStep - (steps[i] * PE[i]));
        SE_1[i] = (LO_1[i] > 0) ? (HighStep / LO_1[i]) : 0;
        LO_2[i] = (SE_1[i] > 0) ? (HighStep - ((steps[i] * PE[i]) + ((steps[i] * PE[i]) / SE_1[i]))) : 0;
        SE_2[i] = (LO_2[i] > 0) ? (HighStep / LO_2[i]) : 0;

        if (SE_2[i] == 0) {
          SE_2cur[i] = SE_2[i] + 1;
        }

        if (SE_2cur[i] != SE_2[i]) {
          SE_2cur[i]++;
          if (SE_1[i] == 0) {
            SE_1cur[i] = SE_1[i] + 1;
          }

          if (SE_1cur[i] != SE_1[i]) {
            SE_1cur[i]++;
            PEcur[i]++;

            if (PEcur[i] == PE[i]) {
              cur[i]++;
              PEcur[i] = 0;
              digitalWrite(jointStepPin[i], LOW);
              delayMicroseconds(distDelay);
              disDelayCur += distDelay;

              if (dirs[i] == 0) {
                jointStepM[i]--;
              } else {
                jointStepM[i]++;
              }
            }
          } else {
            SE_1cur[i] = 0;
          }
        } else {
          SE_2cur[i] = 0;
        }
      }
    }

    // Increment current step
    highStepCur++;
    for (int i = 0; i < 9; i++) {
      digitalWrite(jointStepPin[i], HIGH);
    }

    stepDelay = curDelay - disDelayCur;
    if (stepDelay < minSpeedDelay) {
      stepDelay = minSpeedDelay;
    }
    delayMicroseconds(stepDelay);
  }
  unsigned long moveEnd = micros();
  float elapsedSeconds = (moveEnd - moveStart) / 1000000.0f;
  //debug = String(elapsedSeconds);

  // Set rounding speed to last move speed
  rndSpeed = curDelay;

  // Update the original step monitor variables
}



/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//DRIVE MOTORS G
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

void driveMotorsG(int J1step, int J2step, int J3step, int J4step, int J5step, int J6step, int J7step, int J8step, int J9step, int J1dir, int J2dir, int J3dir, int J4dir, int J5dir, int J6dir, int J7dir, int J8dir, int J9dir, String SpeedType, float SpeedVal, float ACCspd, float DCCspd, float ACCramp) {
  int steps[] = { J1step, J2step, J3step, J4step, J5step, J6step, J7step, J8step, J9step };
  int dirs[] = { J1dir, J2dir, J3dir, J4dir, J5dir, J6dir, J7dir, J8dir, J9dir };

  // FIND HIGHEST STEP
  int HighStep = 0;
  for (int i = 0; i < 9; i++) {
    if (steps[i] > HighStep) {
      HighStep = steps[i];
    }
  }

  // FIND ACTIVE JOINTS
  int Jactive = 0;
  for (int i = 0; i < 9; i++) {
    if (steps[i] >= 1) {
      Jactive++;
    }
  }

  // Array of active joints, current steps, PE, SE, LO, and their current states
  int active[9] = { 0 };
  int cur[9] = { 0 };
  int PE[9] = { 0 }, SE_1[9] = { 0 }, SE_2[9] = { 0 }, LO_1[9] = { 0 }, LO_2[9] = { 0 };
  int PEcur[9] = { 0 }, SE_1cur[9] = { 0 }, SE_2cur[9] = { 0 };

  int highStepCur = 0;
  float curDelay = 0;
  float speedSP;
  float moveDist;

  // SET DIRECTIONS
  for (int i = 0; i < 9; i++) {
    if (dirs[i] == jointMotDir[i]) {
      digitalWrite(jointDirPin[i], HIGH);
    } else {
      digitalWrite(jointDirPin[i], LOW);
    }
  }

  delayMicroseconds(15);

  ///// CALC SPEEDS /////
  float calcStepGap = minSpeedDelay;
  speedViolation = "0";  // Reset speed violation flag

  // Set speed for seconds or mm per sec
  if (SpeedType == "s") {
    speedSP = (SpeedVal * 1000000) * 1.2;
    calcStepGap = speedSP / HighStep;
  } else if (SpeedType == "m") {
    if (SpeedVal >= maxMMperSec) {
      SpeedVal = maxMMperSec;
      speedViolation = "1";
    }
    SpeedVal = ((SpeedVal / maxMMperSec) * 100);
    calcStepGap = minSpeedDelay / (SpeedVal / 100);
  } else if (SpeedType == "p") {
    calcStepGap = minSpeedDelay / (SpeedVal / 100);
  }

  // Ensure calcStepGap is not less than minSpeedDelay
  if (calcStepGap <= minSpeedDelay) {
    calcStepGap = minSpeedDelay;
    speedViolation = "1";
  }

  ///// DRIVE MOTORS /////
  while ((cur[0] != steps[0] || cur[1] != steps[1] || cur[2] != steps[2] || cur[3] != steps[3] || cur[4] != steps[4] || cur[5] != steps[5] || cur[6] != steps[6] || cur[7] != steps[7] || cur[8] != steps[8]) && estopActive == false) {
    curDelay = calcStepGap;

    float distDelay = 30;
    float disDelayCur = 0;

    for (int i = 0; i < 9; i++) {
      if (cur[i] < steps[i]) {
        PE[i] = (HighStep / steps[i]);
        LO_1[i] = (HighStep - (steps[i] * PE[i]));
        SE_1[i] = LO_1[i] > 0 ? (HighStep / LO_1[i]) : 0;
        LO_2[i] = SE_1[i] > 0 ? HighStep - ((steps[i] * PE[i]) + ((steps[i] * PE[i]) / SE_1[i])) : 0;
        SE_2[i] = LO_2[i] > 0 ? (HighStep / LO_2[i]) : 0;

        if (SE_2[i] == 0) SE_2cur[i] = SE_2[i] + 1;
        if (SE_2cur[i] != SE_2[i]) {
          SE_2cur[i]++;
          if (SE_1[i] == 0) SE_1cur[i] = SE_1[i] + 1;
          if (SE_1cur[i] != SE_1[i]) {
            SE_1cur[i]++;
            PEcur[i]++;
            if (PEcur[i] == PE[i]) {
              cur[i]++;
              PEcur[i] = 0;
              digitalWrite(jointStepPin[i], LOW);
              delayMicroseconds(distDelay);
              disDelayCur += distDelay;
              jointStepM[i] += (dirs[i] == 0) ? -1 : 1;
            }
          } else {
            SE_1cur[i] = 0;
          }
        } else {
          SE_2cur[i] = 0;
        }
      }
    }

    highStepCur++;
    for (int i = 0; i < 9; i++) {
      digitalWrite(jointStepPin[i], HIGH);
    }
    delayMicroseconds(curDelay - disDelayCur);
  }

  // set rounding speed to last move speed
  rndSpeed = curDelay;

  // assign the updated values back to the original step monitors
}



/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//DRIVE MOTORS L
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

void driveMotorsL(int J1step, int J2step, int J3step, int J4step, int J5step, int J6step, int J7step, int J8step, int J9step, int J1dir, int J2dir, int J3dir, int J4dir, int J5dir, int J6dir, int J7dir, int J8dir, int J9dir, float curDelay) {
  // Array of steps, directions, pins, motor directions, and step counters
  int steps[9] = { J1step, J2step, J3step, J4step, J5step, J6step, J7step, J8step, J9step };
  int dirs[9] = { J1dir, J2dir, J3dir, J4dir, J5dir, J6dir, J7dir, J8dir, J9dir };

  // Array of active joints, current steps, PE, SE, LO, and their current states
  int active[9] = { 0 };
  int cur[9] = { 0 };
  int PE[9] = { 0 }, SE_1[9] = { 0 }, SE_2[9] = { 0 }, LO_1[9] = { 0 }, LO_2[9] = { 0 };
  int PEcur[9] = { 0 }, SE_1cur[9] = { 0 }, SE_2cur[9] = { 0 };

  // FIND HIGHEST STEP
  int HighStep = 0;
  for (int i = 0; i < 9; i++) {
    if (steps[i] > HighStep) {
      HighStep = steps[i];
    }
  }

  // FIND ACTIVE JOINTS
  for (int i = 0; i < 9; i++) {
    if (steps[i] >= 1) {
      active[i] = 1;
    }
  }

  // Process lookahead
  if (splineTrue) {
    processSerial();
  }

  // SET DIRECTIONS
  for (int i = 0; i < 9; i++) {
    if (dirs[i] == jointMotDir[i]) {
      digitalWrite(jointDirPin[i], HIGH);
    } else {
      digitalWrite(jointDirPin[i], LOW);
    }
  }

  delayMicroseconds(15);

  int highStepCur = 0;

  // DRIVE MOTORS
  while ((cur[0] < steps[0] || cur[1] < steps[1] || cur[2] < steps[2] || cur[3] < steps[3] || cur[4] < steps[4] || cur[5] < steps[5] || cur[6] < steps[6] || cur[7] < steps[7] || cur[8] < steps[8]) && !estopActive) {
    float distDelay = 30;
    float disDelayCur = 0;

    // Process lookahead
    if (splineTrue) {
      processSerial();
    }

    // Iterate through each joint
    for (int i = 0; i < 9; i++) {
      if (cur[i] < steps[i]) {
        PE[i] = (HighStep / steps[i]);
        LO_1[i] = (HighStep - (steps[i] * PE[i]));
        SE_1[i] = (LO_1[i] > 0) ? (HighStep / LO_1[i]) : 0;
        LO_2[i] = (SE_1[i] > 0) ? HighStep - ((steps[i] * PE[i]) + ((steps[i] * PE[i]) / SE_1[i])) : 0;
        SE_2[i] = (LO_2[i] > 0) ? (HighStep / LO_2[i]) : 0;

        if (SE_2[i] == 0) {
          SE_2cur[i] = 1;
        }
        if (SE_2cur[i] != SE_2[i]) {
          SE_2cur[i]++;
          if (SE_1[i] == 0) {
            SE_1cur[i] = 1;
          }
          if (SE_1cur[i] != SE_1[i]) {
            SE_1cur[i]++;
            PEcur[i]++;
            if (PEcur[i] == PE[i]) {
              cur[i]++;
              PEcur[i] = 0;
              digitalWrite(jointStepPin[i], LOW);
              delayMicroseconds(distDelay);
              disDelayCur += distDelay;
              jointStepM[i] += (dirs[i] == 0) ? -1 : 1;
            }
          } else {
            SE_1cur[i] = 0;
          }
        } else {
          SE_2cur[i] = 0;
        }
      }
    }

    // Increment current step
    highStepCur++;
    for (int i = 0; i < 9; i++) {
      digitalWrite(jointStepPin[i], HIGH);
    }
    delayMicroseconds(curDelay - disDelayCur);
  }

  // Assign the updated values back to the original step monitors
}


/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//MOVE J
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

void moveJ(String inData, bool response, bool precalc, bool simspeed) {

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
  float Rounding = inData.substring(RndStart + 3, WristConStart).toFloat();
  WristCon = inData.substring(WristConStart + 1, LoopModeStart);
  String LoopMode = inData.substring(LoopModeStart + 2);
  parseLoopMode(LoopMode);


  SolveInverseKinematics();

  // destination joint angles (arm from IK + external-axis targets)
  float angle[9] = { JangleOut[0], JangleOut[1], JangleOut[2], JangleOut[3], JangleOut[4],
                     JangleOut[5], J7_In, J8_In, J9_In };

  if (precalc) {
    // virtual robot: just commit the destination steps without driving
    for (int i = 0; i < numJoints; i++) {
      jointStepM[i] = (int)((angle[i] + jointAxisLimNeg[i]) * jointStepDeg[i]);
    }
  }

  else {
    int dir[9], stepDif[9], axisFault[9];
    int TotalAxisFault = planJointMove(angle, stepDif, dir, axisFault);

    //send move command if no axis limit error
    if (TotalAxisFault == 0 && KinematicError == 0) {
      resetEncoders();
      if (simspeed) {
        driveMotorsG(abs(stepDif[0]), abs(stepDif[1]), abs(stepDif[2]), abs(stepDif[3]), abs(stepDif[4]), abs(stepDif[5]), abs(stepDif[6]), abs(stepDif[7]), abs(stepDif[8]), dir[0], dir[1], dir[2], dir[3], dir[4], dir[5], dir[6], dir[7], dir[8], SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
      } else {
        driveMotorsJ(abs(stepDif[0]), abs(stepDif[1]), abs(stepDif[2]), abs(stepDif[3]), abs(stepDif[4]), abs(stepDif[5]), abs(stepDif[6]), abs(stepDif[7]), abs(stepDif[8]), dir[0], dir[1], dir[2], dir[3], dir[4], dir[5], dir[6], dir[7], dir[8], SpeedType, SpeedVal, ACCspd, DCCspd, ACCramp);
      }
      checkEncoders();
      if (response == true) {
        sendRobotPos();
      }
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
}

