/// @file main.cpp
/// @author your name (you@domain.com)
/// @brief Integrated UDP communication for robot control
/// @version 0.2
/// @date 2025-08-26 
/// @copyright Copyright (c) 2025

#include "robot_types.h"
#include "dr_timer.h"
#include "motionexample.h"
#include <iostream>
#include <vector>
#include <array>
#include <cstring>
#include <thread>
#include <chrono>
#include <atomic>
#include <csignal>
#include <mutex>
#include <time.h>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

using namespace std;

// ====== NETWORK PARAMETERS ======
constexpr char SIM_IP[]    = "127.0.0.1";
constexpr int  SEND_PORT   = 20001; // Send commands to Python
constexpr int  RECV_PORT   = 30010; // Receive telemetry from Python

// ====== CONTROL PARAMETERS ======
constexpr int DOF = 12;
constexpr int PACKET_SIZE = DOF * 5; // kp|pos|kd|vel|tau_ff = 60 floats
constexpr int TELE_NUM_FLOATS = 45;

// ====== TELEMETRY STRUCTURE ======
struct Telemetry {
    double timestamp;               // 8 bytes
    float  values[TELE_NUM_FLOATS]; // 45 floats
    // indices: rpy(3) + acc(3) + angvel(3) + q(12) + dq(12) + tau(12) = 45 floats
};

// ====== GLOBAL VARIABLES ======
std::atomic<bool> g_running{true};
std::atomic<bool> is_message_updated_{false};
RobotData g_robot_data;
std::mutex g_robot_data_mutex;

// UDP Sockets
int send_sock = -1;
int recv_sock = -1;
sockaddr_in sim_addr;

void handle_sigint(int) {
    g_running = false;
    cout << "\n[INFO] Shutting down gracefully...\n";
}

// ====== CALLBACK FUNCTION ======
void OnMessageUpdate(uint32_t code) {
    if (code == 0x0906) {
        is_message_updated_ = true;
    }
}

// ====== UTILITY FUNCTIONS ======
void PrintRobotCmd(const RobotCmd& cmd) {
    // static int print_counter = 0;
    // if (++print_counter % 1000 == 0) { // Print every 1000 calls to reduce spam
        for (int i = 0; i < 12; i++) { // Only print first 4 joints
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

std::array<float, PACKET_SIZE> PackRobotCmd(const RobotCmd& cmd) {
    std::array<float, PACKET_SIZE> payload{};

    // 1) kp
    for (int i = 0; i < DOF; ++i)
        payload[i] = cmd.joint_cmd[i].kp;

    // 2) pos
    for (int i = 0; i < DOF; ++i)
        payload[DOF + i] = cmd.joint_cmd[i].position;

    // 3) kd
    for (int i = 0; i < DOF; ++i)
        payload[2 * DOF + i] = cmd.joint_cmd[i].kd;

    // 4) vel
    for (int i = 0; i < DOF; ++i)
        payload[3 * DOF + i] = cmd.joint_cmd[i].velocity;

    // 5) tau_ff
    for (int i = 0; i < DOF; ++i)
        payload[4 * DOF + i] = cmd.joint_cmd[i].torque;

    return payload;
}

// ====== UDP COMMUNICATION FUNCTIONS ======
bool InitUDPSockets() {
    // ====== Create send socket ======
    send_sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (send_sock < 0) {
        cerr << "[ERROR] Cannot create send socket!\n";
        return false;
    }

    sim_addr = {};
    sim_addr.sin_family = AF_INET;
    sim_addr.sin_port = htons(SEND_PORT);
    if (inet_pton(AF_INET, SIM_IP, &sim_addr.sin_addr) != 1) {
        cerr << "[ERROR] inet_pton SIM_IP failed!\n";
        close(send_sock);
        return false;
    }

    // ====== Create receive socket ======
    recv_sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (recv_sock < 0) {
        cerr << "[ERROR] Cannot create receive socket!\n";
        close(send_sock);
        return false;
    }

    // Allow address reuse
    int opt = 1;
    setsockopt(recv_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in recv_addr = {};
    recv_addr.sin_family = AF_INET;
    recv_addr.sin_port = htons(RECV_PORT);
    recv_addr.sin_addr.s_addr = INADDR_ANY;

    if (bind(recv_sock, reinterpret_cast<sockaddr*>(&recv_addr), sizeof(recv_addr)) < 0) {
        perror("[ERROR] Bind recv socket failed");
        close(send_sock);
        close(recv_sock);
        return false;
    }

    cout << "[INFO] UDP Sockets initialized successfully\n";
    cout << "[INFO] Send to " << SIM_IP << ":" << SEND_PORT << endl;
    cout << "[INFO] Receive at 0.0.0.0:" << RECV_PORT << endl;
    
    return true;
}

void CleanupUDPSockets() {
    if (send_sock >= 0) {
        close(send_sock);
        send_sock = -1;
    }
    if (recv_sock >= 0) {
        close(recv_sock);
        recv_sock = -1;
    }
}

bool SendRobotCmd(const RobotCmd& cmd) {
    if (send_sock < 0) return false;
    
    auto payload = PackRobotCmd(cmd);
    
    ssize_t sent = sendto(
        send_sock,
        reinterpret_cast<const char*>(payload.data()),
        PACKET_SIZE * sizeof(float),
        0,
        reinterpret_cast<const sockaddr*>(&sim_addr),
        sizeof(sim_addr)
    );

    if (sent < 0) {
        perror("[ERROR] sendto failed");
        return false;
    }
    
    return true;
}

// ====== RECEIVER THREAD ======
void recv_thread_func() {
    constexpr size_t TELE_SIZE = sizeof(double) + TELE_NUM_FLOATS * sizeof(float);
    std::array<char, 1024> buf{};
    sockaddr_in src_addr{};
    socklen_t src_len = sizeof(src_addr);
    
    // Set socket timeout to avoid blocking indefinitely
    struct timeval timeout;
    timeout.tv_sec = 0;
    timeout.tv_usec = 1000; // 1ms timeout
    setsockopt(recv_sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

    while (g_running) {
        ssize_t n = recvfrom(recv_sock, buf.data(), buf.size(), 0,
                             (sockaddr*)&src_addr, &src_len);
        if (n < 0) {
            // No data available, continue
            continue;
        }
        if (static_cast<size_t>(n) < TELE_SIZE) {
            cerr << "[WARN] Telemetry size mismatch: got " << n << " bytes\n";
            continue;
        }

        Telemetry tele{};
        std::memcpy(&tele.timestamp, buf.data(), sizeof(double));
        std::memcpy(&tele.values[0], buf.data() + sizeof(double), TELE_NUM_FLOATS * sizeof(float));

        // Update global robot data
        {
            std::lock_guard<std::mutex> lock(g_robot_data_mutex);
            
            // Update IMU data
            g_robot_data.imu.angle_roll = tele.values[0];
            g_robot_data.imu.angle_pitch = tele.values[1];
            g_robot_data.imu.angle_yaw = tele.values[2];
            g_robot_data.imu.acc_x = tele.values[3];
            g_robot_data.imu.acc_y = tele.values[4];
            g_robot_data.imu.acc_z = tele.values[5];
            g_robot_data.imu.angular_velocity_roll = tele.values[6];
            g_robot_data.imu.angular_velocity_pitch = tele.values[7];
            g_robot_data.imu.angular_velocity_yaw = tele.values[8];
            
            // Update joint data (positions, velocities, torques)
            for (int i = 0; i < DOF; i++) {
                g_robot_data.joint_data.joint_data[i].position = tele.values[9 + i];
                g_robot_data.joint_data.joint_data[i].velocity = tele.values[21 + i];
                g_robot_data.joint_data.joint_data[i].torque = tele.values[33 + i];
                g_robot_data.joint_data.joint_data[i].temperature = 25.0f; // Default temperature
            }
            
            g_robot_data.tick = static_cast<uint32_t>(tele.timestamp * 1000); // Convert to milliseconds
        }

        // Trigger message update callback
        OnMessageUpdate(0x0906);
    }
}

// ====== ROBOT STATE INITIALIZATION (替代 RobotStateInit) ======
void RobotStateInit() {
    RobotCmd init_cmd;
    memset(&init_cmd, 0, sizeof(init_cmd));
    
    // Set all joints to zero position with moderate gains
    for (int i = 0; i < DOF; i++) {
        init_cmd.joint_cmd[i].position = 0.0f;
        init_cmd.joint_cmd[i].velocity = 0.0f;
        init_cmd.joint_cmd[i].torque = 0.0f;
        init_cmd.joint_cmd[i].kp = 20.0f; // Lower gains for initialization
        init_cmd.joint_cmd[i].kd = 0.5f;
    }
    
    // Send initialization command multiple times to ensure receipt
    for (int i = 0; i < 10; i++) {
        SendRobotCmd(init_cmd);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    cout << "[INFO] Robot state initialized - all joints to zero position\n";
}

// ====== CONTROL GET FUNCTION (替代 ControlGet) ======
enum ControlMode {
    ROBOT = 0,
    SDK = 1
};

void ControlGet(ControlMode mode) {
    if (mode == ROBOT) {
        cout << "[INFO] Returning control to robot's original algorithm\n";
        // In a real implementation, this might send a special control handover command
        // For simulation, we'll just stop sending commands
        g_running = false;
    } else {
        cout << "[INFO] SDK maintaining control\n";
    }
}

// ====== MAIN FUNCTION ======
int main(int argc, char* argv[]) {
    signal(SIGINT, handle_sigint);
    
    DRTimer set_timer;
    double now_time, start_time;
    RobotCmd robot_joint_cmd;
    memset(&robot_joint_cmd, 0, sizeof(robot_joint_cmd));

    // Initialize UDP sockets
    if (!InitUDPSockets()) {
        cerr << "[ERROR] Failed to initialize UDP sockets\n";
        return 1;
    }

    // Initialize motion example
    MotionExample robot_set_up_demo;
    
    // Initialize robot data
    memset(&g_robot_data, 0, sizeof(g_robot_data));

    // Start receiver thread
    std::thread recv_thread(recv_thread_func);

    // Timer initialization
    set_timer.TimeInit(1); // 1ms cycle
    
    // Robot state initialization
    RobotStateInit();
    
    start_time = set_timer.GetCurrentTime();
    robot_set_up_demo.GetInitData(g_robot_data.joint_data, 0.000);
    
    int time_tick = 0;
    cout << "[INFO] Starting control loop...\n";
    
    while (g_running) {
        if (set_timer.TimerInterrupt() == true) {
            continue; // Wait for timer
        }
        
        now_time = set_timer.GetIntervalTime(start_time);
        time_tick++;
        
        // Get current robot data (thread-safe)
        RobotData current_robot_data;
        {
            std::lock_guard<std::mutex> lock(g_robot_data_mutex);
            current_robot_data = g_robot_data;
        }
        
        // Motion control logic
        if (time_tick < 1000) {
            robot_set_up_demo.PreStandUp(robot_joint_cmd, now_time, current_robot_data);
        }
        if (time_tick == 1000) {
            robot_set_up_demo.GetInitData(current_robot_data.joint_data, now_time);
        }
        if (time_tick > 1000) {
            robot_set_up_demo.StandUp(robot_joint_cmd, now_time, current_robot_data);
        }
        // if (time_tick >= 10000) {
        //     ControlGet(ROBOT);
        //     break;
        // }
        
        // Send command if message updated
        if (is_message_updated_) {
            SendRobotCmd(robot_joint_cmd);
            is_message_updated_ = false; // Reset flag
        }
        
        // Print status (reduced frequency)
        if (time_tick % 1000 == 0) {
            cout << "Now time: " << now_time << " ms, time_tick: " << time_tick 
                 << " state: " << is_message_updated_ << endl;
            PrintRobotCmd(robot_joint_cmd);
        }
    }
    
    // Cleanup
    cout << "[INFO] Cleaning up...\n";
    g_running = false;
    
    if (recv_thread.joinable()) {
        recv_thread.join();
    }
    
    CleanupUDPSockets();
    cout << "[INFO] Program exited successfully.\n";
    
    return 0;
}