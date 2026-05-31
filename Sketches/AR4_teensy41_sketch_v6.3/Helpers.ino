// Small shared helpers used by the command handlers.
// (Part of the AR4 sketch - see AR4_config.h for shared declarations.)

// Returns 1 if the move's destination master step would leave the valid travel
// range [0, stepLim], else 0. The destination is (stepM - stepDif), since
// stepDif is defined as (current - target). The 'dir' argument is unused now and
// kept only for call-site compatibility. (The old test "stepM + stepDif > stepLim"
// had the wrong sign and never caught over-travel in the positive direction.)
int axisLimitFault(int dir, int stepM, int stepDif, int stepLim) {
  (void)dir;
  int target = stepM - stepDif;
  if (target < 0 || target > stepLim) {
    return 1;
  }
  return 0;
}

// Plans a joint move to the absolute target angle[] (J1..J6 in degrees, J7..J9 in
// their own units). For each joint it fills stepDif (signed: current - target) and
// the motor direction, records the per-axis limit fault, and returns the total
// number of axis-limit faults. Uses the global joint state arrays.
int planJointMove(const float angle[9], int stepDif[9], int dir[9], int axisFault[9]) {
  int faults = 0;
  for (int i = 0; i < 9; i++) {
    int futStepM = (int)((angle[i] + jointAxisLimNeg[i]) * jointStepDeg[i]);
    stepDif[i] = jointStepM[i] - futStepM;
    dir[i] = (stepDif[i] <= 0) ? 1 : 0;
    axisFault[i] = axisLimitFault(dir[i], jointStepM[i], stepDif[i], jointStepLim[i]);
    faults += axisFault[i];
  }
  return faults;
}

// Like planJointMove but only plans the 6 arm joints; external axes J7-J9 are left
// stationary (stepDif/dir/fault forced to 0). Use for moves that don't drive the
// external axes (cartesian/tool jogs, circle/arc waypoints) so they can't drift.
int planArmMove(const float angle[6], int stepDif[9], int dir[9], int axisFault[9]) {
  int faults = 0;
  for (int i = 0; i < 6; i++) {
    int futStepM = (int)((angle[i] + jointAxisLimNeg[i]) * jointStepDeg[i]);
    stepDif[i] = jointStepM[i] - futStepM;
    dir[i] = (stepDif[i] <= 0) ? 1 : 0;
    axisFault[i] = axisLimitFault(dir[i], jointStepM[i], stepDif[i], jointStepLim[i]);
    faults += axisFault[i];
  }
  for (int i = 6; i < 9; i++) {
    stepDif[i] = 0;
    dir[i] = 0;
    axisFault[i] = 0;
  }
  return faults;
}

// Parses the 6 per-joint loop-mode digits (open/closed loop) out of the
// command's "Lm" field into the global jointLoopMode[] array.
void parseLoopMode(String lm) {
  lm.trim();
  jointLoopMode[0] = lm.substring(0, 1).toInt();
  jointLoopMode[1] = lm.substring(1, 2).toInt();
  jointLoopMode[2] = lm.substring(2, 3).toInt();
  jointLoopMode[3] = lm.substring(3, 4).toInt();
  jointLoopMode[4] = lm.substring(4, 5).toInt();
  jointLoopMode[5] = lm.substring(5).toInt();
}
