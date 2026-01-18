/// @file motionexample.cpp
/// @author ysc (www.deeprobotics.cn)
/// @brief 
/// @version 0.1
/// @date 2023-03-03 
/// @copyright Copyright (c) 2023

#include "motionexample.h"



Vec3 goal_angle_fl, goal_angle_hl, goal_angle_fr, goal_angle_hr;
Vec3 init_angle_fl, init_angle_fr, init_angle_hl, init_angle_hr;
double init_time;

/// @brief Spend 1 s putting the robot's legs away and preparing to stand
/// @param cmd Issue control command
/// @param time Current timestamp
/// @param data_state Real-time status data of robot
void MotionExample::PreStandUp(RobotCmd &cmd, double time,RobotData &data_state) {
  double standup_time = 1.0;
  double cycle_time = 0.01;
  goal_angle_fl << 0 * kDegree2Radian, -70 * kDegree2Radian,
    150 * kDegree2Radian;
  goal_angle_fr << 0 * kDegree2Radian, -70 * kDegree2Radian,
    150 * kDegree2Radian;
  goal_angle_hl << 0 * kDegree2Radian, -70 * kDegree2Radian,
    150 * kDegree2Radian;
  goal_angle_hr << 0 * kDegree2Radian, -70 * kDegree2Radian,
    150 * kDegree2Radian;

  if (time <= init_time + standup_time) {
    SwingToAngle(init_angle_fl, goal_angle_fl, standup_time, time - init_time,
                 cycle_time, "FL", cmd, data_state);
    SwingToAngle(init_angle_fr, goal_angle_fr, standup_time, time - init_time,
                 cycle_time, "FR", cmd,data_state);
    SwingToAngle(init_angle_hl, goal_angle_hl, standup_time, time - init_time,
                 cycle_time, "HL", cmd,data_state);
    SwingToAngle(init_angle_hr, goal_angle_hr, standup_time, time - init_time,
                 cycle_time, "HR", cmd,data_state);
  }
}

/// @brief Spend 1.5s standing
/// @param cmd Issue control command
/// @param time Current timestamp
/// @param data_state Real-time status data of robot
void MotionExample::StandUp(RobotCmd &cmd, double time,RobotData &data_state) {
  double standup_time = 1.5;
  double cycle_time = 0.01;
    goal_angle_fl << 0 * kDegree2Radian, -42 * kDegree2Radian,
      78 * kDegree2Radian;
  goal_angle_fr << 0 * kDegree2Radian, -42 * kDegree2Radian,
      78 * kDegree2Radian;
  goal_angle_hl << 0 * kDegree2Radian, -42 * kDegree2Radian,
      78 * kDegree2Radian;
  goal_angle_hr << 0 * kDegree2Radian, -42 * kDegree2Radian,
      78 * kDegree2Radian;

  if (time <= init_time + standup_time) {
    SwingToAngle(init_angle_fl, goal_angle_fl, standup_time, time - init_time,
                 cycle_time, "FL", cmd, data_state);
    SwingToAngle(init_angle_fr, goal_angle_fr, standup_time, time - init_time,
                 cycle_time, "FR", cmd,data_state);
    SwingToAngle(init_angle_hl, goal_angle_hl, standup_time, time - init_time,
                 cycle_time, "HL", cmd,data_state);
    SwingToAngle(init_angle_hr, goal_angle_hr, standup_time, time - init_time,
                 cycle_time, "HR", cmd,data_state);
  }else{
    for (int i = 0; i < 12; i++) {
      cmd.joint_cmd[i].torque = 0;
      cmd.joint_cmd[i].kp = 80;
      cmd.joint_cmd[i].kd = 0.7;
    }
    for (int i = 0; i < 4; i++) {
      cmd.joint_cmd[3*i].position = 0;
      cmd.joint_cmd[3*i+1].position = -42 * kDegree2Radian;
      cmd.joint_cmd[3*i+2].position = 78 * kDegree2Radian;
      cmd.joint_cmd[3*i].velocity = 0;
      cmd.joint_cmd[3*i+1].velocity = 0;
      cmd.joint_cmd[3*i+2].velocity = 0;
    }
  }
}

/// @brief Only the current moment and angle are recorded
/// @param data Current joint data
/// @param time Current timestamp
void MotionExample::GetInitData(LegData data, double time) {
  init_time = time;
  // Only the current moment and angle are recorded
  init_angle_fl[0] = data.fl_leg[0].position;
  init_angle_fl[1] = data.fl_leg[1].position;
  init_angle_fl[2] = data.fl_leg[2].position;

  init_angle_fr[0] = data.fr_leg[0].position;
  init_angle_fr[1] = data.fr_leg[1].position;
  init_angle_fr[2] = data.fr_leg[2].position;

  init_angle_hl[0] = data.hl_leg[0].position;
  init_angle_hl[1] = data.hl_leg[1].position;
  init_angle_hl[2] = data.hl_leg[2].position;

  init_angle_hr[0] = data.hr_leg[0].position;
  init_angle_hr[1] = data.hr_leg[1].position;
  init_angle_hr[2] = data.hr_leg[2].position;
}

/// @brief Specifically achieve swinging one leg of the robot to a specified position within a specified time
/// @param initial_angle 
/// @param final_angle
/// @param total_time
/// @param run_time
/// @param cycle_time Control cycle, default is 1ms
/// @param side Control which leg, FL is the left front leg, FR is the right front leg, HL is the left and right leg, and HR is the right rear leg
/// @param cmd Issue control command
/// @param data Real-time status data of robot
void MotionExample::SwingToAngle(Vec3 initial_angle, Vec3 final_angle,
                                 double total_time, double run_time,
                                 double cycle_time, string side,
                                 RobotCmd &cmd,
                                 RobotData &data) {
  Vec3 goal_angle;
  Vec3 goal_angle_next;
  Vec3 goal_angle_next2;
  Vec3 goal_velocity;
  int leg_side;

  if (side == "FL")
    leg_side = 0;
  else if (side == "FR")
    leg_side = 1;
  else if (side == "HL")
    leg_side = 2;
  else if (side == "HR")
    leg_side = 3;
  else
    cout << "Leg Side Error!!!" << endl;

  final_angle = final_angle;
  for (int j = 0; j < 3; j++) {
    CubicSpline(initial_angle[j], 0, (double)final_angle[j], 0, run_time,
                cycle_time, total_time, goal_angle[j], goal_angle_next[j],
                goal_angle_next2[j]);
  }

  goal_velocity = (goal_angle_next - goal_angle) / cycle_time;

  ///< The following two methods can be used to complete joint control. By default, position control mode is used, and hybrid control mode is supported

  ///< Joint pd control - position control method, namely, issuing kp, kd, goal_ angle，goal_ Vel, feedforward force tor=0, joint end completes joint pd control closed-loop
  if(true){
    // cmd.joint_cmd[3 * leg_side].kp = 60;
    // cmd.joint_cmd[3 * leg_side + 1].kp = 60;
    // cmd.joint_cmd[3 * leg_side + 2].kp = 60;
    // cmd.joint_cmd[3 * leg_side].kd = 0.7;
    // cmd.joint_cmd[3 * leg_side + 1].kd = 0.7;
    // cmd.joint_cmd[3 * leg_side + 2].kd = 0.7;
    // cmd.joint_cmd[3 * leg_side].position = goal_angle[0];
    // cmd.joint_cmd[3 * leg_side + 1].position = goal_angle[1];
    // cmd.joint_cmd[3 * leg_side + 2].position = goal_angle[2];
    // cmd.joint_cmd[3 * leg_side].velocity = goal_velocity[0];
    // cmd.joint_cmd[3 * leg_side + 1].velocity = goal_velocity[1];
    // cmd.joint_cmd[3 * leg_side + 2].velocity = goal_velocity[2];
    // for (int i = 0; i < 12; i++) {
    //   cmd.joint_cmd[i].torque = 0;
    // }
    cmd.joint_cmd[3 * leg_side].kp = 100;
    cmd.joint_cmd[3 * leg_side + 1].kp = 100;
    cmd.joint_cmd[3 * leg_side + 2].kp = 100;
    cmd.joint_cmd[3 * leg_side].kd = 2.5;
    cmd.joint_cmd[3 * leg_side + 1].kd = 2.5;
    cmd.joint_cmd[3 * leg_side + 2].kd = 2.5;
    cmd.joint_cmd[3 * leg_side].position = goal_angle[0];
    cmd.joint_cmd[3 * leg_side + 1].position = goal_angle[1];
    cmd.joint_cmd[3 * leg_side + 2].position = goal_angle[2];
    cmd.joint_cmd[3 * leg_side].velocity = 0;
    cmd.joint_cmd[3 * leg_side + 1].velocity = 0;
    cmd.joint_cmd[3 * leg_side + 2].velocity = 0;
    for (int i = 0; i < 12; i++) {
      cmd.joint_cmd[i].torque = 0;
    }
  } else{
    ///< Joint pd control - force control method, i.e. kp, kd, goal_ angle，goal_ Set level to 0
    ///< The upper layer obtains real-time joint data and compares it with the target, performs pd control, calculates the expected torque of each joint, and sends it as a feedforward force tor to the joint end, which directly executes the target torque
    cmd.joint_cmd[3 * leg_side].kp = 0;
    cmd.joint_cmd[3 * leg_side + 1].kp = 0;
    cmd.joint_cmd[3 * leg_side + 2].kp = 0;
    cmd.joint_cmd[3 * leg_side].kd = 0;
    cmd.joint_cmd[3 * leg_side + 1].kd = 0;
    cmd.joint_cmd[3 * leg_side + 2].kd = 0;
    cmd.joint_cmd[3 * leg_side].position = 0;
    cmd.joint_cmd[3 * leg_side + 1].position = 0;
    cmd.joint_cmd[3 * leg_side + 2].position = 0;
    cmd.joint_cmd[3 * leg_side].velocity = 0;
    cmd.joint_cmd[3 * leg_side + 1].velocity = 0;
    cmd.joint_cmd[3 * leg_side + 2].velocity = 0;
    cmd.joint_cmd[3* leg_side].torque = 60 * (goal_angle[0] - data.joint_data.joint_data[3* leg_side].position)
                                    + 0.7 * (goal_velocity[0] - data.joint_data.joint_data[3* leg_side].velocity);
    cmd.joint_cmd[3* leg_side+1].torque = 80 * (goal_angle[1] - data.joint_data.joint_data[3* leg_side+1].position)
                                    + 0.7 * (goal_velocity[1] - data.joint_data.joint_data[3* leg_side+1].velocity);
    cmd.joint_cmd[3* leg_side+2].torque = 80 * (goal_angle[2] - data.joint_data.joint_data[3* leg_side+2].position)
                                    + 0.7 * (goal_velocity[2] - data.joint_data.joint_data[3* leg_side+2].velocity);
  }
}

/// @brief Interpolation to find the path point, i.e. the target angle for each control cycle
/// @param init_position 
/// @param init_velocity 
/// @param goal_position 
/// @param goal_velocity 
/// @param run_time 
/// @param cycle_time Control cycle, default is 1ms
/// @param total_time 
/// @param sub_goal_position Target angle for the control cycle
/// @param sub_goal_position_next Target angle for the next control cycle
/// @param sub_goal_position_next2 Target angle for the next and next control cycle
void MotionExample::CubicSpline(double init_position, double init_velocity,
                                double goal_position, double goal_velocity,
                                double run_time, double cycle_time,
                                double total_time, double &sub_goal_position,
                                double &sub_goal_position_next,
                                double &sub_goal_position_next2) {
  double a, b, c, d;
  d = init_position;
  c = init_velocity;
  a = (goal_velocity * total_time - 2 * goal_position + init_velocity * total_time +
       2 * init_position) /
      pow(total_time, 3);
  b = (3 * goal_position - goal_velocity * total_time - 2 * init_velocity * total_time -
       3 * init_position) /
      pow(total_time, 2);

  if (run_time > total_time)
    run_time = total_time;
  sub_goal_position = a * pow(run_time, 3) + b * pow(run_time, 2) + c * run_time + d;

  if (run_time + cycle_time > total_time)
    run_time = total_time - cycle_time;
  sub_goal_position_next = a * pow(run_time + cycle_time, 3) +
                      b * pow(run_time + cycle_time, 2) +
                      c * (run_time + cycle_time) + d;

  if (run_time + cycle_time * 2 > total_time)
    run_time = total_time - cycle_time * 2;
  sub_goal_position_next2 = a * pow(run_time + cycle_time * 2, 3) +
                       b * pow(run_time + cycle_time * 2, 2) +
                       c * (run_time + cycle_time * 2) + d;
}

// @file motionexample_enhanced.cpp
/// @brief Implementation of enhanced motion control with IK

// Implementation of original functions (same as before)
// ... [Previous implementation code] ...

// New IK implementation

void MotionExample::ForwardKinematics(double hip_angle, double thigh_angle, 
                                               double calf_angle, Vec3 &foot_pos) {
    // Hip joint rotation (around Z axis)
    // Thigh joint rotation (around Y axis) 
    // Calf joint rotation (around Y axis)
    
    double c_hip = cos(hip_angle);
    double s_hip = sin(hip_angle);
    double c_thigh = cos(thigh_angle);
    double s_thigh = sin(thigh_angle);
    double c_calf = cos(calf_angle);
    double s_calf = sin(calf_angle);
    
    // Position of thigh joint relative to hip
    Vec3 thigh_joint_pos(leg_params.hip_length * c_hip, 
                         leg_params.hip_length * s_hip, 0);
    
    // Position of calf joint relative to hip
    Vec3 calf_joint_pos = thigh_joint_pos + 
                          Vec3(leg_params.thigh_length * c_hip * c_thigh,
                               leg_params.thigh_length * s_hip * c_thigh,
                               -leg_params.thigh_length * s_thigh);
    
    // Position of foot relative to hip
    double total_calf_angle = thigh_angle + calf_angle;
    foot_pos = calf_joint_pos + 
               Vec3(leg_params.calf_length * c_hip * cos(total_calf_angle),
                    leg_params.calf_length * s_hip * cos(total_calf_angle), 
                    -leg_params.calf_length * sin(total_calf_angle)) +
               Vec3(leg_params.foot_offset * c_hip * cos(total_calf_angle),
                    leg_params.foot_offset * s_hip * cos(total_calf_angle),
                    -leg_params.foot_offset * sin(total_calf_angle));
}

bool MotionExample::InverseKinematics(const Vec3 &target_pos, Vec3 &joint_angles) {
    double x = target_pos[0];
    double y = target_pos[1]; 
    double z = target_pos[2];
    
    // Hip angle (rotation around Z axis)
    double hip_angle = atan2(y, x);
    
    // Distance from hip joint to target in XY plane
    double r_xy = sqrt(x*x + y*y) - leg_params.hip_length;
    
    // Distance from thigh joint to target
    double r_total = sqrt(r_xy*r_xy + z*z);
    
    // Check if target is reachable
    double max_reach = leg_params.thigh_length + leg_params.calf_length + leg_params.foot_offset;
    double min_reach = abs(leg_params.thigh_length - leg_params.calf_length - leg_params.foot_offset);
    
    if (r_total > max_reach || r_total < min_reach) {
        return false; // Target unreachable
    }
    
    // Thigh angle using law of cosines
    double L1 = leg_params.thigh_length;
    double L2 = leg_params.calf_length + leg_params.foot_offset;
    
    double cos_thigh = (L1*L1 + r_total*r_total - L2*L2) / (2*L1*r_total);
    cos_thigh = max(-1.0, min(1.0, cos_thigh)); // Clamp to [-1, 1]
    
    double alpha = acos(cos_thigh);
    double beta = atan2(-z, r_xy);
    double thigh_angle = -(alpha + beta);
    
    // Calf angle using law of cosines
    double cos_calf = (L1*L1 + L2*L2 - r_total*r_total) / (2*L1*L2);
    cos_calf = max(-1.0, min(1.0, cos_calf)); // Clamp to [-1, 1]
    
    double calf_angle = M_PI - acos(cos_calf);
    
    joint_angles[0] = hip_angle;
    joint_angles[1] = thigh_angle;
    joint_angles[2] = calf_angle;
    
    return true;
}

Vec3 MotionExample::GenerateCircleTrajectory(const Vec3 &center_pos, double radius, double phase, const Vec3 &normal) {
    // Create two orthogonal vectors in the plane perpendicular to normal
    Vec3 u, v;
    
    if (abs(normal[0]) < 0.9) {
        u = Vec3(0, -normal[2], normal[1]).normalized();
    } else {
        u = Vec3(-normal[2], 0, normal[0]).normalized(); 
    }
    v = normal.cross(u).normalized();
    
    // Generate point on circle
    Vec3 circle_point = center_pos + radius * (cos(phase) * u - sin(phase) * v);
    
    return circle_point;
}

void MotionExample::DrawCircleInAir(RobotCmd &cmd, double time, RobotData &data_state, string side, const Vec3 &circle_center, double radius, double period, double start_time) {
    
    if (time < start_time) {
        return; // Not time to start yet
    }
    
    double elapsed_time = time - start_time;
    double phase = 2 * M_PI * elapsed_time / period;
    
    // Generate target position on circle
    Vec3 target_pos = GenerateCircleTrajectory(circle_center, radius, phase);
    
    // Solve inverse kinematics
    Vec3 target_angles;
    if (!InverseKinematics(target_pos, target_angles)) {
        cout << "IK solution not found for " << side << " leg!" << endl;
        return;
    }
    
    // Convert leg side string to index
    int leg_side;
    if (side == "FL") leg_side = 0;
    else if (side == "FR") leg_side = 1;
    else if (side == "HL") leg_side = 2;
    else if (side == "HR") leg_side = 3;
    else {
        cout << "Invalid leg side: " << side << endl;
        return;
    }
    
    // Set joint commands
    cmd.joint_cmd[3 * leg_side].kp = 80;
    cmd.joint_cmd[3 * leg_side + 1].kp = 80;
    cmd.joint_cmd[3 * leg_side + 2].kp = 80;
    cmd.joint_cmd[3 * leg_side].kd = 2.0;
    cmd.joint_cmd[3 * leg_side + 1].kd = 2.0;
    cmd.joint_cmd[3 * leg_side + 2].kd = 2.0;
    
    // cmd.joint_cmd[3 * leg_side].position = target_angles[0];
    cmd.joint_cmd[3 * leg_side].position = 0;
    cmd.joint_cmd[3 * leg_side + 1].position = target_angles[1] + 42 * kDegree2Radian;
    cmd.joint_cmd[3 * leg_side + 2].position = target_angles[2] + 15 * kDegree2Radian;
    
    cmd.joint_cmd[3 * leg_side].velocity = 0;
    cmd.joint_cmd[3 * leg_side + 1].velocity = 0;
    cmd.joint_cmd[3 * leg_side + 2].velocity = 0;
    
    cmd.joint_cmd[3 * leg_side].torque = 0;
    cmd.joint_cmd[3 * leg_side + 1].torque = 0;
    cmd.joint_cmd[3 * leg_side + 2].torque = 0;
}

void MotionExample::SetLegParameters(const LegParameters &params) {
    leg_params = params;
}

Vec3 MotionExample::GetCurrentFootPosition(string side, const RobotData &data_state) {
    int leg_side;
    if (side == "FL") leg_side = 0;
    else if (side == "FR") leg_side = 1;
    else if (side == "HL") leg_side = 2;
    else if (side == "HR") leg_side = 3;
    else return Vec3(0, 0, 0);
    
    double hip_angle = data_state.joint_data.joint_data[3 * leg_side].position;
    double thigh_angle = data_state.joint_data.joint_data[3 * leg_side + 1].position;
    double calf_angle = data_state.joint_data.joint_data[3 * leg_side + 2].position;
    
    Vec3 foot_pos;
    ForwardKinematics(hip_angle, thigh_angle, calf_angle, foot_pos);
    
    return foot_pos;
}

Vec3 MotionExample::BezierCurve(const Vec3 &p0, const Vec3 &p1, const Vec3 &p2, const Vec3 &p3, double t) {
    double u = 1.0 - t;
    double tt = t * t;
    double uu = u * u;
    double uuu = uu * u;
    double ttt = tt * t;
    
    Vec3 point = uuu * p0; // (1-t)^3 * P0
    point += 3 * uu * t * p1; // 3(1-t)^2 * t * P1
    point += 3 * u * tt * p2; // 3(1-t) * t^2 * P2
    point += ttt * p3; // t^3 * P3
    
    return point;
}

Vec3 MotionExample::GenerateStepTrajectory(const Vec3 &step_center, double step_length, double step_height, double phase, double stance_ratio) {
    Vec3 target_pos;
    
    // Normalize phase to 0-1 range
    phase = fmod(phase, 1.0);
    if (phase < 0) phase += 1.0;
    
    if (phase <= stance_ratio) {
        // STANCE PHASE: Foot moves backward on ground (robot moves forward)
        double stance_progress = phase / stance_ratio;
        
        // Linear motion from front to back
        double x_offset = step_length * 0.5 * (1.0 - 2.0 * stance_progress);
        target_pos = step_center + Vec3(x_offset, 0, 0);
        
    } else {
        // SWING PHASE: Foot lifts up and swings forward
        double swing_progress = (phase - stance_ratio) / (1.0 - stance_ratio);
        
        // Define Bezier control points for swing trajectory
        Vec3 p0 = step_center + Vec3(-step_length * 0.5, 0, 0); // Back position (start of swing)
        Vec3 p1 = step_center + Vec3(-step_length * 0.25, 0, step_height * 0.5); // Control point 1
        Vec3 p2 = step_center + Vec3(step_length * 0.25, 0, step_height); // Control point 2 (peak)
        Vec3 p3 = step_center + Vec3(step_length * 0.5, 0, 0); // Front position (end of swing)
        
        target_pos = BezierCurve(p0, p1, p2, p3, swing_progress);
    }
    
    return target_pos;
}

void MotionExample::PerformSteppingMotion(RobotCmd &cmd, double time, RobotData &data_state, string side, const Vec3 &step_center, double step_length, double step_height, double step_period, double start_time) {
    
    // if (time < start_time) {
    //     return; // Not time to start yet
    // }
    
    double elapsed_time = time - start_time;
    double phase = elapsed_time / step_period;
    
    // Generate target position for step trajectory
    Vec3 target_pos = GenerateStepTrajectory(step_center, step_length, step_height, phase);
    
    // Solve inverse kinematics
    Vec3 target_angles;
    if (!InverseKinematics(target_pos, target_angles)) {
        cout << "IK solution not found for " << side << " leg step!" << endl;
        return;
    }
    
    // Convert leg side string to index
    int leg_side;
    if (side == "FL") leg_side = 0;
    else if (side == "FR") leg_side = 1;
    else if (side == "HL") leg_side = 2;
    else if (side == "HR") leg_side = 3;
    else {
        cout << "Invalid leg side: " << side << endl;
        return;
    }
    
    // Set joint commands with appropriate gains
    double kp_val = 100;
    double kd_val = 3.0;
    
    // During swing phase, use higher gains for better tracking
    double current_phase = fmod(elapsed_time / step_period, 1.0);
    if (current_phase > 0.6) { // Swing phase
        kp_val = 120;
        kd_val = 4.0;
    }
    
    cmd.joint_cmd[3 * leg_side].kp = kp_val;
    cmd.joint_cmd[3 * leg_side + 1].kp = kp_val;
    cmd.joint_cmd[3 * leg_side + 2].kp = kp_val;
    cmd.joint_cmd[3 * leg_side].kd = kd_val;
    cmd.joint_cmd[3 * leg_side + 1].kd = kd_val;
    cmd.joint_cmd[3 * leg_side + 2].kd = kd_val;
    
    // Apply angle offsets to match robot's coordinate system
    cmd.joint_cmd[3 * leg_side].position = 0;
    // cmd.joint_cmd[3 * leg_side + 1].position = target_angles[1] + 42 * kDegree2Radian;
    cmd.joint_cmd[3 * leg_side + 1].position = target_angles[1] + 84 * kDegree2Radian;
    cmd.joint_cmd[3 * leg_side + 2].position = target_angles[2] - 30 * kDegree2Radian;
    
    cmd.joint_cmd[3 * leg_side].velocity = 0;
    cmd.joint_cmd[3 * leg_side + 1].velocity = 0;
    cmd.joint_cmd[3 * leg_side + 2].velocity = 0;
    
    cmd.joint_cmd[3 * leg_side].torque = 0;
    cmd.joint_cmd[3 * leg_side + 1].torque = 0;
    cmd.joint_cmd[3 * leg_side + 2].torque = 0;
}

void MotionExample::WalkForward(RobotCmd &cmd, double time, RobotData &data_state, double step_length, double step_height, double step_period, double start_time) {
    
    // if (time < start_time) {
    //   std::cout << "Hello01" << std::endl;
    //   return;
    // }
    
    // Define step centers for each leg (relative to hip joints)
    Vec3 fl_center(0.25, 0.15, -0.35); // Front Left
    Vec3 fr_center(0.25, 0.15, -0.35); // Front Right
    Vec3 hl_center(0.25, 0.15, -0.35); // Hind Left
    Vec3 hr_center(0.25, 0.15, -0.35); // Hind Right
    
    // Phase offsets for trot gait (diagonal legs move together)
    double fl_start = start_time;
    double hr_start = start_time;                    // FL and HR move together
    double fr_start = start_time + step_period * 5.0; // FR and HL move together (offset by half period)
    double hl_start = start_time + step_period * 5.0;
    
    // Perform stepping motion for each leg
    PerformSteppingMotion(cmd, time, data_state, "FL", fl_center, step_length, step_height, step_period, fl_start);
    PerformSteppingMotion(cmd, time, data_state, "FR", fr_center, step_length, step_height, step_period, fr_start);
    PerformSteppingMotion(cmd, time, data_state, "HL", hl_center, step_length, step_height, step_period, hl_start);
    PerformSteppingMotion(cmd, time, data_state, "HR", hr_center, step_length, step_height, step_period, hr_start);

}

void MotionExample::ShiftBody1(RobotCmd &cmd, double time, RobotData &data_state)
{
    double standup_time = 1.5;
  double cycle_time = 0.01;
    goal_angle_fl << 0 * kDegree2Radian, -42 * kDegree2Radian,
      78 * kDegree2Radian;
  goal_angle_fr << -0 * kDegree2Radian, -42 * kDegree2Radian,
      78 * kDegree2Radian;
  goal_angle_hl << -10 * kDegree2Radian, -42 * kDegree2Radian,
      78 * kDegree2Radian;
  goal_angle_hr << 10 * kDegree2Radian, -42 * kDegree2Radian,
      78 * kDegree2Radian;

  if (time <= init_time + standup_time) {
    SwingToAngle(init_angle_fl, goal_angle_fl, standup_time, time - init_time,
                 cycle_time, "FL", cmd, data_state);
    SwingToAngle(init_angle_fr, goal_angle_fr, standup_time, time - init_time,
                 cycle_time, "FR", cmd,data_state);
    SwingToAngle(init_angle_hl, goal_angle_hl, standup_time, time - init_time,
                 cycle_time, "HL", cmd,data_state);
    SwingToAngle(init_angle_hr, goal_angle_hr, standup_time, time - init_time,
                 cycle_time, "HR", cmd,data_state);
  }
}

void MotionExample::ShiftBody2(RobotCmd &cmd, double time, RobotData &data_state)
{
    double standup_time = 1.5;
  double cycle_time = 0.01;
    goal_angle_fl << 0 * kDegree2Radian, -42 * kDegree2Radian,
      158 * kDegree2Radian;
  goal_angle_fr << -10 * kDegree2Radian, -42 * kDegree2Radian,
      78 * kDegree2Radian;
  goal_angle_hl << -10 * kDegree2Radian, -42 * kDegree2Radian,
      78 * kDegree2Radian;
  goal_angle_hr << 10 * kDegree2Radian, -42 * kDegree2Radian,
      78 * kDegree2Radian;

  if (time <= init_time + standup_time) {
    SwingToAngle(init_angle_fl, goal_angle_fl, standup_time, time - init_time,
                 cycle_time, "FL", cmd, data_state);
    SwingToAngle(init_angle_fr, goal_angle_fr, standup_time, time - init_time,
                 cycle_time, "FR", cmd,data_state);
    SwingToAngle(init_angle_hl, goal_angle_hl, standup_time, time - init_time,
                 cycle_time, "HL", cmd,data_state);
    SwingToAngle(init_angle_hr, goal_angle_hr, standup_time, time - init_time,
                 cycle_time, "HR", cmd,data_state);
  }
}

void MotionExample::ShiftBody3(RobotCmd &cmd, double time, RobotData &data_state)
{
    double standup_time = 1.5;
  double cycle_time = 0.01;
    goal_angle_fl << 0 * kDegree2Radian, 90 * kDegree2Radian,
      78 * kDegree2Radian;
  goal_angle_fr << -10 * kDegree2Radian, -42 * kDegree2Radian,
      78 * kDegree2Radian;
  goal_angle_hl << -10 * kDegree2Radian, -42 * kDegree2Radian,
      78 * kDegree2Radian;
  goal_angle_hr << 10 * kDegree2Radian, -42 * kDegree2Radian,
      78 * kDegree2Radian;

  if (time <= init_time + standup_time) {
    SwingToAngle(init_angle_fl, goal_angle_fl, standup_time, time - init_time,
                 cycle_time, "FL", cmd, data_state);
    SwingToAngle(init_angle_fr, goal_angle_fr, standup_time, time - init_time,
                 cycle_time, "FR", cmd,data_state);
    SwingToAngle(init_angle_hl, goal_angle_hl, standup_time, time - init_time,
                 cycle_time, "HL", cmd,data_state);
    SwingToAngle(init_angle_hr, goal_angle_hr, standup_time, time - init_time,
                 cycle_time, "HR", cmd,data_state);
  }
}

