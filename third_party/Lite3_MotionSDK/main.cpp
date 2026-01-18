/// @file main.cpp
/// @author your name (you@domain.com)
/// @brief 
/// @version 0.1
/// @date 2022-09-13 
/// @copyright Copyright (c) 2022

#include "udpsocket.hpp"
#include "udpserver.hpp"
#include "sender.h"
#include "dr_timer.h"
#include "receiver_simulation.h"
#include "motionexample.h"
#include <iostream>
#include <time.h>
#include <string.h>

using namespace std;

bool is_message_updated_ = false; ///< Flag to check if message has been updated

/**
 * @brief Callback function to set message update flag
 * 
 * @param code The code indicating the type of message received
 */
void OnMessageUpdate(uint32_t code){
    if(code == 0x0906){
        is_message_updated_ = true;
    }
}
void PrintRobotData(const RobotData& data) {
    cout << "========== ROBOT DATA ==========" << endl;
    cout << "Tick: " << data.tick << endl;
    
    // In dữ liệu IMU
    cout << "--- IMU Data ---" << endl;
    cout << "Roll: " << data.imu.angle_roll << "°" << endl;
    cout << "Pitch: " << data.imu.angle_pitch << "°" << endl;
    cout << "Yaw: " << data.imu.angle_yaw << "°" << endl;
    cout << "Angular Velocity - Roll: " << data.imu.angular_velocity_roll << "°/s" << endl;
    cout << "Angular Velocity - Pitch: " << data.imu.angular_velocity_pitch << "°/s" << endl;
    cout << "Angular Velocity - Yaw: " << data.imu.angular_velocity_yaw << "°/s" << endl;
    cout << "Acceleration X: " << data.imu.acc_x << " m/s²" << endl;
    cout << "Acceleration Y: " << data.imu.acc_y << " m/s²" << endl;
    cout << "Acceleration Z: " << data.imu.acc_z << " m/s²" << endl;
    
    // In dữ liệu các khớp
    cout << "--- Joint Data ---" << endl;
    const char* leg_names[] = {"FL", "FR", "HL", "HR"};
    const char* joint_names[] = {"Hip", "Thigh", "Calf"};
    
    for (int leg = 0; leg < 4; leg++) {
        cout << leg_names[leg] << " Leg:" << endl;
        for (int joint = 0; joint < 3; joint++) {
            int idx = leg * 3 + joint;
            cout << "  " << joint_names[joint] << " (J" << idx << "): "
                 << "pos=" << data.joint_data.joint_data[idx].position << "rad, "
                 << "vel=" << data.joint_data.joint_data[idx].velocity << "rad/s, "
                 << "tor=" << data.joint_data.joint_data[idx].torque << "Nm, "
                 << "temp=" << data.joint_data.joint_data[idx].temperature << "°C" << endl;
        }
    }
    
    // In dữ liệu lực tiếp xúc
    cout << "--- Contact Forces ---" << endl;
    for (int leg = 0; leg < 4; leg++) {
        cout << leg_names[leg] << " Leg Force: "
             << "X=" << data.contact_force.leg_force[leg*3] << "N, "
             << "Y=" << data.contact_force.leg_force[leg*3+1] << "N, "
             << "Z=" << data.contact_force.leg_force[leg*3+2] << "N" << endl;
    }
    cout << "================================" << endl;
}

void PrintRobotCmd(const RobotCmd& cmd) {
    // static int print_counter = 0;
    // if (++print_counter % 1000 == 0) { // Print every 1000 calls to reduce spam
        for (int i = 0; i < 12; i++) { // Only print first 12 joints
            cout << "Joint " << i 
                 << " pos=" << cmd.joint_cmd[i].position
                 << " vel=" << cmd.joint_cmd[i].velocity
                 << " tor=" << cmd.joint_cmd[i].torque
                 << " kp=" << cmd.joint_cmd[i].kp
                 << " kd=" << cmd.joint_cmd[i].kd
                 << endl;
        }
    // }
}

int main(int argc, char* argv[]){
    DRTimer set_timer;
    double now_time, start_time;
    RobotCmd robot_joint_cmd;
    memset(&robot_joint_cmd, 0, sizeof(robot_joint_cmd));

    Sender* send_cmd = new Sender("0.0.0.0", 43893);              ///< Create send thread
    ReceiverSimulation* robot_data_recv = new ReceiverSimulation();                            ///< Create a receive resolution
    robot_data_recv->RegisterCallBack(OnMessageUpdate);
    MotionExample robot_controller;                                            ///< Demos for testing can be deleted by yourself
    
    // Get robot data reference
    RobotData& robot_data = robot_data_recv->GetState();  // Fixed: removed pointer dereference

    robot_data_recv->StartWork();
    set_timer.TimeInit(1);  ///< Timer initialization, input: cycle; Unit: ms
    send_cmd->RobotStateInit();  ///< Return all joints to zero and gain control

    start_time = set_timer.GetCurrentTime(); ///< Obtain time for algorithm usage
    robot_controller.GetInitData(robot_data.joint_data,0.000);  ///< Obtain all joint states once before each stage (action)
    
    int time_tick = 0;
    double circle_start_time = 0;
    bool circle_started = false;

    while(1){
        if (set_timer.TimerInterrupt() == true){
            continue;
        }
        now_time = set_timer.GetIntervalTime(start_time);
        time_tick++;
        
        // Phase 1: Prepare to stand up (0-1 seconds)
        if(time_tick < 1000){
            robot_controller.PreStandUp(robot_joint_cmd, now_time, robot_data);
            if(time_tick == 999) {
                cout << "Phase 1 complete: Legs prepared" << endl;
            }
        } 

        // Reset initial data for next phase
        if(time_tick == 1000){
            robot_controller.GetInitData(robot_data.joint_data, now_time);
        }

        // Phase 2: Stand up (1-2.5 seconds)
        if(time_tick > 1000 && time_tick < 2500){
            robot_controller.StandUp(robot_joint_cmd, now_time, robot_data);
            if(time_tick == 2499) {
                cout << "Phase 2 complete: Robot standing" << endl;
            }
        }

         if(time_tick == 2500){
            robot_controller.GetInitData(robot_data.joint_data, now_time);
        }

        // // Phase 3: Draw circle with front left leg (2.5-10 seconds)  
        // if(time_tick >= 2500){
        //     if(!circle_started) {
        //         circle_start_time = now_time;
        //         circle_started = true;
        //         cout << "Phase 3 started: Drawing circle with FL leg" << endl;
                
        //         // Print current foot position
        //         Vec3 current_pos = robot_controller.GetCurrentFootPosition("FL", robot_data);
        //         cout << "FL foot current position: x=" << current_pos[0] 
        //              << " y=" << current_pos[1] << " z=" << current_pos[2] << endl;
        //     }
            
        //     // Keep other legs in standing position
        //     for (int i = 3; i < 12; i++) { // Skip FL leg (joints 0,1,2)
        //         robot_joint_cmd.joint_cmd[i].torque = 0;
        //         robot_joint_cmd.joint_cmd[i].kp = 80;
        //         robot_joint_cmd.joint_cmd[i].kd = 0.7;
        //     }
            
        //     // Set standing position for other legs
        //     const char* other_legs[] = {"FR", "HL", "HR"};
        //     for(int leg = 0; leg < 3; leg++) {
        //         int leg_idx = leg + 1; // Skip FL (0)
        //         robot_joint_cmd.joint_cmd[3*leg_idx].position = 0;
        //         robot_joint_cmd.joint_cmd[3*leg_idx+1].position = -42 * kDegree2Radian;
        //         robot_joint_cmd.joint_cmd[3*leg_idx+2].position = 78 * kDegree2Radian;
        //         robot_joint_cmd.joint_cmd[3*leg_idx].velocity = 0;
        //         robot_joint_cmd.joint_cmd[3*leg_idx+1].velocity = 0;
        //         robot_joint_cmd.joint_cmd[3*leg_idx+2].velocity = 0;
        //     }
            
        //     // Draw circle with FL leg
        //     Vec3 circle_center(0.25, 0.15, -0.25); // Center of circle relative to hip joint
        //     double radius = 0.05; // 5cm radius circle
        //     double period = 3.0;  // 3 seconds for one complete circle
            
        //     robot_controller.DrawCircleInAir(robot_joint_cmd, now_time, robot_data, "FL", circle_center, radius, period, circle_start_time);
        //     robot_controller.DrawCircleInAir(robot_joint_cmd, now_time, robot_data, "FR", circle_center, radius, period, circle_start_time);
        //     robot_controller.DrawCircleInAir(robot_joint_cmd, now_time, robot_data, "HL", circle_center, radius, period, circle_start_time);
        //     robot_controller.DrawCircleInAir(robot_joint_cmd, now_time, robot_data, "HR", circle_center, radius, period, circle_start_time);
            
        //     // Print progress every second
        //     if(time_tick % 1000 == 0) {
        //         double elapsed = now_time - circle_start_time;
        //         double circles_completed = elapsed / period;
        //         cout << "Circles completed: " << circles_completed << endl;
        //     }
        // }

        // Updated main.cpp usage example:
        // Replace the circle drawing section with step trajectory:

        // // Phase 3: Perform stepping motion with one leg (2.5-10 seconds)  
        // if(time_tick >= 2500){
        //     if(!circle_started) {
        //         circle_start_time = now_time;
        //         circle_started = true;
        //         cout << "Phase 3 started: Stepping motion with FL leg" << endl;
        //     }
            
        //     // Keep other legs in standing position
        //     for (int i = 3; i < 12; i++) { // Skip FL leg (joints 0,1,2)
        //         robot_joint_cmd.joint_cmd[i].torque = 0;
        //         robot_joint_cmd.joint_cmd[i].kp = 80;
        //         robot_joint_cmd.joint_cmd[i].kd = 0.7;
        //     }
            
        //     // Set standing position for other legs
        //     for(int leg = 1; leg < 4; leg++) { // FR, HL, HR
        //         robot_joint_cmd.joint_cmd[3*leg].position = 0;
        //         robot_joint_cmd.joint_cmd[3*leg+1].position = -42 * kDegree2Radian;
        //         robot_joint_cmd.joint_cmd[3*leg+2].position = 78 * kDegree2Radian;
        //         robot_joint_cmd.joint_cmd[3*leg].velocity = 0;
        //         robot_joint_cmd.joint_cmd[3*leg+1].velocity = 0;
        //         robot_joint_cmd.joint_cmd[3*leg+2].velocity = 0;
        //     }
            
        //     // Perform stepping motion with FL leg
        //     Vec3 step_center(0.25, 0.15, -0.35); // Center position for FL leg
        //     double step_length = 0.20;  // 10cm forward step
        //     double step_height = 0.20;  // 5cm lift height
        //     double step_period = 2.0;   // 2 seconds per step cycle
            
        //     robot_controller.PerformSteppingMotion(robot_joint_cmd, now_time, robot_data, "FL", step_center, step_length, step_height, step_period, circle_start_time);
        // }

        // Phase 4: Full walking motion 
        if(time_tick >= 2500) {
            if(time_tick == 2500) { circle_start_time = now_time; circle_started = true; cout << "Phase 4: Full walking motion started" << endl; }
            // // Keep other legs in standing position
            // for (int i = 3; i < 12; i++) { // Skip FL leg (joints 0,1,2)
            //     robot_joint_cmd.joint_cmd[i].torque = 0;
            //     robot_joint_cmd.joint_cmd[i].kp = 80;
            //     robot_joint_cmd.joint_cmd[i].kd = 0.7;
            // }
            
            // // Set standing position for other legs
            // for(int leg = 1; leg < 4; leg++) { // FR, HL, HR
            //     robot_joint_cmd.joint_cmd[3*leg].position = 0;
            //     robot_joint_cmd.joint_cmd[3*leg+1].position = -42 * kDegree2Radian;
            //     robot_joint_cmd.joint_cmd[3*leg+2].position = 78 * kDegree2Radian;
            //     robot_joint_cmd.joint_cmd[3*leg].velocity = 0;
            //     robot_joint_cmd.joint_cmd[3*leg+1].velocity = 0;
            //     robot_joint_cmd.joint_cmd[3*leg+2].velocity = 0;
            // }
            
            double walk_start_time = start_time + 60.0; 
            double step_length = 0.3; // 16cm steps 
            double step_height = 0.15; // 8cm lift height 
            double step_period = 1.0; // 1.5 seconds per step cycle 
            robot_controller.WalkForward(robot_joint_cmd, now_time, robot_data,step_length, step_height, step_period, walk_start_time);
            
            // robot_controller.ShiftBody1(robot_joint_cmd, now_time, robot_data);
        }

        // if(time_tick == 4500){
        //     robot_controller.GetInitData(robot_data.joint_data, now_time);
        // }

        // if(time_tick > 4500 && time_tick < 6500) {
        //     robot_controller.ShiftBody2(robot_joint_cmd, now_time, robot_data);
        // }

        // if(time_tick == 6500){
        //     robot_controller.GetInitData(robot_data.joint_data, now_time);
        // }

        // if(time_tick > 6500) {
        //     robot_controller.ShiftBody3(robot_joint_cmd, now_time, robot_data);
        // }
        
        if(is_message_updated_){
            send_cmd->SendCmd(robot_joint_cmd);   
        }  
    }
    
    // Clean up
    robot_data_recv->StopWork();
    delete robot_data_recv;
    delete send_cmd;
    
    return 0;
}

