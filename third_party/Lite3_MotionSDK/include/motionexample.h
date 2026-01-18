#include "receiver.h"
#include "robot_types.h"
#include <time.h>
#include <string.h>
#include <cmath>
#include "Eigen/Dense"
#include <map>
#include <string>
#include <cmath>
#include <iostream>
using namespace std;
using namespace Eigen;

using namespace std;
using namespace Eigen;

typedef Matrix<double, 3, 1> Vec3;

const double kDegree2Radian = 3.1415926 / 180;

// Robot leg parameters (example values - adjust based on your robot)
struct LegParameters {
    double hip_length   = 0.1167;  // L1
    double thigh_length = 0.30;    // L2
    double calf_length  = 0.31;    // L3
    double foot_offset  = 0.039;   // Rfoot
};

class MotionExample{
  private:
      LegParameters leg_params;
  public:
    /// @brief Spend 1 s putting the robot's legs away and preparing to stand
    /// @param cmd Issue control command
    /// @param time Current timestamp
    /// @param data_state Real-time status data of robot
    void PreStandUp(RobotCmd &cmd, double time,RobotData &data_state);
    
    /// @brief Spend 1.5s standing
    /// @param cmd Issue control command
    /// @param time Current timestamp
    /// @param data_state Real-time status data of robot
    void StandUp(RobotCmd &cmd, double time,RobotData &data_state);

    /// @brief Specifically achieve swinging one leg of the robot to a specified position within a specified time
    /// @param initial_angle 
    /// @param final_angle
    /// @param total_time
    /// @param run_time
    /// @param cycle_time Control cycle, default is 1ms
    /// @param side Control which leg, FL is the left front leg, FR is the right front leg, HL is the left and right leg, and HR is the right rear leg
    /// @param cmd Issue control command
    /// @param data Real-time status data of robot
    void SwingToAngle(Vec3 initial_angle, Vec3 final_angle, double total_time, double run_time, double cycle_time, string side, RobotCmd &cmd,  RobotData &data);

    /// @brief Interpolation to find the path point, i.e. the target angle for each control cycle
    /// @param init_position 
    /// @param init_velocity 
    /// @param goal_position 
    /// @param goal_velocity 
    /// @param run_time 
    /// @param cycle_time 
    /// @param total_time 
    /// @param sub_goal_position Target angle for the control cycle
    /// @param sub_goal_position_next Target angle for the next control cycle
    /// @param sub_goal_position_next2 Target angle for the next and next control cycle
    void CubicSpline(double init_position, double init_velocity, double goal_position, double goal_velocity, double run_time, double cycle_time, double total_time, double &sub_goal_position, double &sub_goal_position_next, double &sub_goal_position_next2);
    
    /// @brief Only the current moment and angle are recorded
    /// @param data Current joint data
    /// @param time Current timestamp
    void GetInitData(LegData data, double time);

    // New IK functions for circle drawing
    
    /// @brief Forward kinematics - convert joint angles to foot position
    /// @param hip_angle Hip joint angle (radians)
    /// @param thigh_angle Thigh joint angle (radians) 
    /// @param calf_angle Calf joint angle (radians)
    /// @param foot_pos Output foot position [x, y, z] relative to hip joint
    void ForwardKinematics(double hip_angle, double thigh_angle, double calf_angle, Vec3 &foot_pos);
    
    /// @brief Inverse kinematics - convert desired foot position to joint angles
    /// @param target_pos Target foot position [x, y, z] relative to hip joint
    /// @param joint_angles Output joint angles [hip, thigh, calf] in radians
    /// @return true if IK solution exists, false otherwise
    bool InverseKinematics(const Vec3 &target_pos, Vec3 &joint_angles);
    
    /// @brief Generate circular trajectory points in 3D space
    /// @param center_pos Center position of circle relative to hip joint
    /// @param radius Circle radius (m)
    /// @param phase Current phase angle (0 to 2π)
    /// @param normal Circle normal vector (default: horizontal circle in YZ plane)
    /// @return Target position on circle
    Vec3 GenerateCircleTrajectory(const Vec3 &center_pos, double radius, double phase, const Vec3 &normal = Vec3(1, 0, 0));
    
    /// @brief Make one leg draw a small circle in air
    /// @param cmd Robot command to be filled
    /// @param time Current timestamp
    /// @param data_state Real-time robot data
    /// @param side Which leg ("FL", "FR", "HL", "HR")
    /// @param circle_center Center of circle relative to hip joint
    /// @param radius Circle radius (m)
    /// @param period Time for one complete circle (seconds)
    /// @param start_time When to start the circle motion
    void DrawCircleInAir(RobotCmd &cmd, double time, RobotData &data_state,string side, const Vec3 &circle_center, double radius, double period, double start_time);
    
    /// @brief Set leg parameters for IK calculations
    /// @param params Leg geometric parameters
    void SetLegParameters(const LegParameters &params);
    
    /// @brief Get current foot position using forward kinematics
    /// @param side Which leg ("FL", "FR", "HL", "HR")  
    /// @param data_state Current robot data
    /// @return Current foot position relative to hip joint
    Vec3 GetCurrentFootPosition(string side, const RobotData &data_state);

    /// @brief Generate Bezier curve trajectory for stepping motion
    /// @param p0 Start point
    /// @param p1 Control point 1 
    /// @param p2 Control point 2
    /// @param p3 End point
    /// @param t Parameter from 0 to 1
    /// @return Point on Bezier curve
    Vec3 BezierCurve(const Vec3 &p0, const Vec3 &p1, const Vec3 &p2, const Vec3 &p3, double t);
    
    /// @brief Generate step trajectory with stance and swing phases
    /// @param step_center Center position of the step
    /// @param step_length Length of the step forward (m)
    /// @param step_height Maximum height during swing phase (m)
    /// @param phase Current phase (0 to 1 for complete step cycle)
    /// @param stance_ratio Ratio of stance phase (0.6 = 60% stance, 40% swing)
    /// @return Target foot position
    Vec3 GenerateStepTrajectory(const Vec3 &step_center, double step_length, double step_height, double phase, double stance_ratio = 0.6);
    
    /// @brief Make one leg perform stepping motion
    /// @param cmd Robot command to be filled
    /// @param time Current timestamp
    /// @param data_state Real-time robot data
    /// @param side Which leg ("FL", "FR", "HL", "HR")
    /// @param step_center Center position for stepping
    /// @param step_length Forward step length (m)
    /// @param step_height Maximum height during swing (m)
    /// @param step_period Time for one complete step cycle (seconds)
    /// @param start_time When to start the stepping motion
    void PerformSteppingMotion(RobotCmd &cmd, double time, RobotData &data_state, string side, const Vec3 &step_center, double step_length, double step_height, double step_period, double start_time);
                              
    /// @brief Make robot walk forward using alternating leg pattern
    /// @param cmd Robot command to be filled
    /// @param time Current timestamp  
    /// @param data_state Real-time robot data
    /// @param step_length Forward step length (m)
    /// @param step_height Maximum height during swing (m)
    /// @param step_period Time for one complete step cycle (seconds)
    /// @param start_time When to start walking
    void WalkForward(RobotCmd &cmd, double time, RobotData &data_state, double step_length, double step_height, double step_period, double start_time);

    void ShiftBody1(RobotCmd &cmd, double time, RobotData &data_state);
    void ShiftBody2(RobotCmd &cmd, double time, RobotData &data_state);
    void ShiftBody3(RobotCmd &cmd, double time, RobotData &data_state);
};

