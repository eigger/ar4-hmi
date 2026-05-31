//VERSION 6.3

/*  AR4 Robot Control Software
    Copyright (c) 2024, Chris Annin
    All rights reserved.

    You are free to share, copy and redistribute in any medium
    or format.  You are free to remix, transform and build upon
    this material.

    Redistribution and use in source and binary forms, with or without
    modification, are permitted provided that the following conditions are met:

          Redistributions of source code must retain the above copyright
          notice, this list of conditions and the following disclaimer.
          Redistribution of this software in source or binary forms shall be free
          of all charges or fees to the recipient of this software.
          Redistributions in binary form must reproduce the above copyright
          notice, this list of conditions and the following disclaimer in the
          documentation and/or other materials provided with the distribution.
          you must give appropriate credit and indicate if changes were made. You may do
          so in any reasonable manner, but not in any way that suggests the
          licensor endorses you or your use.
          Selling Annin Robotics software, robots, robot parts, or any versions of robots or software based on this
          work is strictly prohibited.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
    ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
    WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
    DISCLAIMED. IN NO EVENT SHALL CHRIS ANNIN BE LIABLE FOR ANY
    DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
    (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
    LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
    ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
    (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
    SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

    chris.annin@gmail.com

*/


// VERSION LOG
// 1.0 - 2/6/21 - initial release
// 1.1 - 2/20/21 - bug fix, calibration offset on negative axis calibration direction axis 2,4,5
// 2.0 - 10/1/22 - added lookahead and spline functionality
// 2.2 - 11/6/22 - added Move V for open cv integrated vision
// 3.0 - 2/3/23 - open loop bypass moved to teensy board / add external axis 8 & 9 / bug fix live jog drift
// 3.1 - 5/10/23 - gcode initial
// 3.2 - 5/12/23 - remove RoboDK kinematics
// 3.3 - 6/4/23 - update geometric kinematics
// 4.0 - 11/5/23 - .txt .ar4 extension, gcode tab, kinematics tab. Initial MK2 release.
// 4.1 - 11/23/23 - bug fix added - R06_neg_matrix[2][3] = -DHparams[5][2]; added to UPdate CMD & GCC diagnostic
// 4.2 - 1/12/24 - bug fix - step direction delay
// 4.3 - 1/21/24 - Gcode to SD card.  Estop button interrupt.
// 4.3.1 - 2/1/24 bug fix - vision snap and find drop down
// 4.4 - 3/2/24 added kinematic error handling
// 4.5 - 6/29/24 simplified drive motors functions with arrays
// 5.0 - 7/14/24 updated kinematics
// 5.1 - 2/15/25 Modbus option
// 5.2 - 6/7/25 Modbus option
// 6.0 - 6/7/25 Virtual Robot
// 6.1 - 8/29/25 updated accel and decel, auto calibrate & microsteps
// 6.2 - 8/29/25 changed bootstrap theme, xbox upgrade
// 6.3 - 10/8/25 - JK - added beta Linux support
// 6.3.1 - split sketch into modules (AR4_config.h, Kinematics/MotorControl/SDCard/Communication.ino)
//         and fixed: SolutionMatrix & xyzuvw_In/Temp out-of-bounds writes, updatejoints loop,
//         printDirectory string compare, driveMotorsJ 'delay' name clash, uninit calcStepGap.
// 6.3.2 - extracted the 50 serial-command handlers out of loop() into named cmd_*() functions
//         in Commands.ino; loop() is now a compact dispatcher (ML rounding chains into the arc
//         via the rndTrue flag instead of reassigning the command string).
// 6.3.3 - homing (LL): drive to limit switch then slowly back off to the release edge.
//         Bug fixes: IK now picks the solution closest to the current pose (was an incoherent
//         per-joint heuristic that flipped configurations near limits); axis limit check now
//         tests the destination step (was wrong-signed and never caught positive over-travel);
//         MoveL no longer overshoots the endpoint (waypoint % clamped to 1.0); fixed MoveC
//         vector-B magnitude typo. Renamed cmd_calibrate -> cmd_homing (LL code unchanged).
// 6.3.4 - readability: per-joint state/config moved from 9 scalars each into joint-indexed
//         arrays (jointStepM/StepDeg/AxisLim*/StepLim/ZeroStep/CalBaseOff/MotDir/CalDir/
//         pins/EncMult/Collision/EncSteps/LoopMode). Pack/unpack boilerplate removed.
//         Added planJointMove()/planArmMove() helpers; move/jog handlers (moveJ, RJ, MV,
//         LJ, LC, LT, JT, MC, MA) now build a target-angle array and call a helper instead
//         of repeating per-axis futStep/stepDif/dir/limit code. Serial protocol unchanged.

#include "AR4_config.h"



/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//MAIN
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

void setup() {
  // run once:
  Serial.begin(9600);
  Serial8.begin(38400);  // Use Serial8 (pins 34 and 35)
  // Initialize Modbus communication
  node.begin(1, Serial8);



  for (int i = 0; i < numJoints; i++) {
    pinMode(jointStepPin[i], OUTPUT);
    pinMode(jointDirPin[i], OUTPUT);
    pinMode(jointCalPin[i], INPUT);
  }

  pinMode(EstopPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(EstopPin), EstopProg, LOW);

  // idle all step pins high
  for (int i = 0; i < numJoints; i++) {
    digitalWrite(jointStepPin[i], HIGH);
  }

  //clear command buffer array
  cmdBuffer1 = "";
  cmdBuffer2 = "";
  cmdBuffer3 = "";
  //reset move command flag
  moveSequence = "";
  flag = "";
  rndTrue = false;
  splineTrue = false;
  splineEndReceived = false;
}


void loop() {

  ////////////////////////////////////
  ///////////start loop///////////////

  if (splineEndReceived == false) {
    processSerial();
  }
  //dont start unless at least one command has been read in
  if (cmdBuffer1 != "") {
    //process data
    estopActive = false;
    inData = cmdBuffer1;
    inData.trim();
    String function = inData.substring(0, 2);
    inData = inData.substring(2);
    KinematicError = 0;
    debug = "";

    // ---- command dispatch ----
    if (function == "BA") cmd_modbusReadHoldingReg();
    else if (function == "BB") cmd_modbusReadCoil();
    else if (function == "BC") cmd_modbusReadInput();
    else if (function == "BD") cmd_modbusReadInputReg();
    else if (function == "BE") cmd_modbusWriteCoil();
    else if (function == "BF") cmd_modbusWriteReg();
    else if (function == "MQ") cmd_modbusQueryDrive();
    else if (function == "HD") cmd_modbusHomeDrive();
    else if (function == "RR") cmd_modbusResetDrive();
    else if (function == "FR") cmd_modbusFaultReset();
    else if (function == "SL") cmd_splineStart();
    else if (function == "SS") cmd_splineStop();
    else if (function == "CL") cmd_closeSerial();
    else if (function == "TL") cmd_testLimitSwitches();
    else if (function == "SE") cmd_setEncoders1000();
    else if (function == "RE") cmd_readEncoders();
    else if (function == "RP") cmd_requestPosition();
    else if (function == "HM") cmd_homePosition();
    else if (function == "CP") cmd_correctPosition();
    else if (function == "UP") cmd_updateParams();
    else if (function == "CE") cmd_calibrateExternalAxis();
    else if (function == "Z7") cmd_zeroJ7();
    else if (function == "Z8") cmd_zeroJ8();
    else if (function == "Z9") cmd_zeroJ9();
    else if (function == "WT") cmd_waitTime();
    else if (function == "ON") cmd_outputOn();
    else if (function == "OF") cmd_outputOff();
    else if (function == "WJ") cmd_waitModbusCoil();
    else if (function == "WK") cmd_waitModbusInput();
    else if (function == "SC") cmd_setModbusCoil();
    else if (function == "SO") cmd_setModbusRegister();
    else if (function == "SP") cmd_sendPosition();
    else if (function == "TM") cmd_echoTestMessage();
    else if (function == "LL") cmd_homing();  // homing (a.k.a. "calibration" in the HMI)
    else if (function == "LC") cmd_liveCartesianJog();
    else if (function == "LJ") cmd_liveJointJog();
    else if (function == "LT") cmd_liveToolJog();
    else if (function == "JT") cmd_jogTool();
    else if (function == "MV") cmd_moveVision();
    else if (function == "RJ") cmd_moveJointsRotation();
    else if (function == "ML" && flag == "") {
      cmd_moveLinear();
      if (rndTrue) cmd_moveArc();  // chained rounding arc
    }
    else if (function == "MJ") cmd_moveJcmd();
    else if (function == "MG") cmd_moveG();
    else if (function == "DG") cmd_deleteProgram();
    else if (function == "RG") cmd_readFiles();
    else if (function == "WC") cmd_writeCommand();
    else if (function == "PG") cmd_playProgram();
    else if (function == "WG") cmd_writePreCalcMove();
    else if (function == "MC") cmd_moveCircle();
    else if (function == "MA" && flag == "") cmd_moveArc();

    //shift cmd buffer
    inData = "";
    cmdBuffer1 = "";
    shiftCMDarray();
  }
}

