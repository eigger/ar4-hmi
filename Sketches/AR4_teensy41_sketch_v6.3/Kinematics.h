/*  AR4 Robot Control Software - Kinematics Header
    Copyright (c) 2024, Chris Annin
    All rights reserved.
*/

#ifndef KINEMATICS_H
#define KINEMATICS_H

#include "Config.h"
#include "MatrixOps.h"

//=============================================================================
// KINEMATICS DATA STRUCTURES
//=============================================================================

/// Robot Base Frame
extern Matrix4x4 Robot_BaseFrame;

/// Robot Tool Frame
extern Matrix4x4 Robot_ToolFrame;

/// Complete Robot Data array
extern tRobot Robot_Data;

// Pointers to robot data sections
extern float *Robot_Kin_DHM_Table;
extern float *Robot_Kin_Base;
extern float *Robot_Kin_Tool;
extern float *Robot_JointLimits_Upper;
extern float *Robot_JointLimits_Lower;
extern float *Robot_Senses;

// DHM Link pointers
extern float *Robot_Kin_DHM_L1;
extern float *Robot_Kin_DHM_L2;
extern float *Robot_Kin_DHM_L3;
extern float *Robot_Kin_DHM_L4;
extern float *Robot_Kin_DHM_L5;
extern float *Robot_Kin_DHM_L6;

//=============================================================================
// FUNCTION DECLARATIONS
//=============================================================================

/// Initialize robot data with AR4 DH parameters
void robot_set_AR();

/// Reset robot base and tool frames
void robot_data_reset();

/// Solve forward kinematics - takes joint angles, outputs Cartesian position
void SolveFowardKinematics();

/// Solve inverse kinematics - takes Cartesian position, outputs joint angles
void SolveInverseKinematics();

/// Update joint estimate for IK
void JointEstimate();

//=============================================================================
// TEMPLATE FUNCTIONS
//=============================================================================

/// Check if joints are within valid limits
template<typename T>
bool robot_joints_valid(const T joints[ROBOT_nDOFs]) {
  for (int i = 0; i < ROBOT_nDOFs; i++) {
    if (joints[i] < -Robot_JointLimits_Lower[i] || joints[i] > Robot_JointLimits_Upper[i]) {
      return false;
    }
  }
  return true;
}

/// Forward kinematics for robot arm (without base/tool frames)
template<typename T>
void forward_kinematics_arm(const T *joints, Matrix4x4 pose) {
  xyzwpr_2_pose(Robot_Kin_Base, pose);
  for (int i = 0; i < ROBOT_nDOFs; i++) {
    Matrix4x4 hi;
    float *dhm_i = Robot_Kin_DHM_Table + i * Table_Size;
    T ji_rad = joints[i] * Robot_Senses[i] * M_PI / 180.0;
    DHM_2_pose(dhm_i[0], dhm_i[1], dhm_i[2] + ji_rad, dhm_i[3], hi);
    Matrix_Multiply_Cumul(pose, hi);
  }
  Matrix4x4 tool_pose;
  xyzwpr_2_pose(Robot_Kin_Tool, tool_pose);
  Matrix_Multiply_Cumul(pose, tool_pose);
}

/// Forward kinematics with xyzuvw output
template<typename T>
void forward_kinematics_robot_xyzuvw(const T joints[ROBOT_nDOFs], T target_xyzuvw[6]) {
  Matrix4x4 pose;
  forward_kinematics_robot(joints, pose);
  pose_2_xyzuvw(pose, target_xyzuvw);
}

/// Forward kinematics returning pose matrix
template<typename T>
void forward_kinematics_robot(const T joints[ROBOT_nDOFs], Matrix4x4 target) {
  Matrix4x4 invBaseFrame;
  Matrix4x4 pose_arm;
  Matrix_Inv(invBaseFrame, Robot_BaseFrame);
  forward_kinematics_arm(joints, pose_arm);
  Matrix_Multiply(target, invBaseFrame, pose_arm);
  Matrix_Multiply_Cumul(target, Robot_ToolFrame);
}

/// Inverse kinematics from pose matrix
template<typename T>
int inverse_kinematics_robot(const Matrix4x4 target, T joints[ROBOT_nDOFs], const T *joints_estimate);

/// Inverse kinematics from xyzuvw
template<typename T>
int inverse_kinematics_robot_xyzuvw(const T target_xyzuvw1[6], T joints[ROBOT_nDOFs], const T *joints_estimate) {
  Matrix4x4 pose;
  xyzuvw_2_pose(target_xyzuvw1, pose);
  return inverse_kinematics_robot(pose, joints, joints_estimate);
}

/// Raw inverse kinematics solver
template<typename T>
void inverse_kinematics_raw(const T pose[16], const tRobot DK, const T joints_approx_in[6], T joints[6], int *nsol);

#endif // KINEMATICS_H
