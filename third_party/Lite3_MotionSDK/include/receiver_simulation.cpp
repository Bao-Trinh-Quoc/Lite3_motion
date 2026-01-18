/// @file receiver_simulation.cpp
/// @author vcb (www.deeprobotics.cn)
/// @brief Implementation of ReceiverSimulation class for UDP robot data reception
/// @version 0.2
/// @date 2025-09-01
/// @copyright Copyright (c) 2025

#include "receiver_simulation.h"
#include <iostream>
#include <cstring>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <mutex>

using namespace std;

// Network parameters
constexpr char RECV_IP[] = "0.0.0.0";
constexpr int RECV_PORT = 30010;
constexpr int TELE_NUM_FLOATS = 45;

// Telemetry structure
struct Telemetry {
    double timestamp;               // 8 bytes
    float  values[TELE_NUM_FLOATS]; // 45 floats
    // indices: rpy(3) + acc(3) + angvel(3) + q(12) + dq(12) + tau(12) = 45 floats
};

ReceiverSimulation::ReceiverSimulation() : recv_sock_(-1), is_running_(false) {
    // Initialize state_rec_
    memset(&state_rec_, 0, sizeof(state_rec_));
    
    // Create UDP socket
    recv_sock_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (recv_sock_ < 0) {
        cerr << "[ERROR] Cannot create receive socket!" << endl;
        return;
    }
    
    // Allow address reuse
    int opt = 1;
    setsockopt(recv_sock_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    
    // Set socket timeout
    struct timeval timeout;
    timeout.tv_sec = 0;
    timeout.tv_usec = 1000; // 1ms timeout
    setsockopt(recv_sock_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    
    // Bind socket
    sockaddr_in recv_addr = {};
    recv_addr.sin_family = AF_INET;
    recv_addr.sin_port = htons(RECV_PORT);
    recv_addr.sin_addr.s_addr = INADDR_ANY;
    
    if (bind(recv_sock_, reinterpret_cast<sockaddr*>(&recv_addr), sizeof(recv_addr)) < 0) {
        perror("[ERROR] Bind receive socket failed");
        close(recv_sock_);
        recv_sock_ = -1;
        return;
    }
    
    cout << "[INFO] ReceiverSimulation initialized on port " << RECV_PORT << endl;
}

ReceiverSimulation::~ReceiverSimulation() {
    // Stop the work thread if running
    is_running_ = false;
    if (work_thread_.joinable()) {
        work_thread_.join();
    }
    
    // Close socket
    if (recv_sock_ >= 0) {
        close(recv_sock_);
    }
    
    cout << "[INFO] ReceiverSimulation destroyed" << endl;
}

void ReceiverSimulation::StartWork() {
    if (recv_sock_ < 0) {
        cerr << "[ERROR] Cannot start receiver - socket not initialized!" << endl;
        return;
    }
    
    is_running_ = true;
    work_thread_ = std::thread(&ReceiverSimulation::Work, this);  // Fixed: was &Receiver::Work
    cout << "[INFO] ReceiverSimulation started" << endl;
}

void ReceiverSimulation::Work() {
    constexpr size_t TELE_SIZE = sizeof(double) + TELE_NUM_FLOATS * sizeof(float);
    std::array<char, 1024> buf{};
    sockaddr_in src_addr{};
    socklen_t src_len = sizeof(src_addr);
    
    while (is_running_) {
        ssize_t n = recvfrom(recv_sock_, buf.data(), buf.size(), 0,
                             (sockaddr*)&src_addr, &src_len);
        if (n < 0) {
            // No data available or timeout, continue
            continue;
        }
        
        if (static_cast<size_t>(n) < TELE_SIZE) {
            cerr << "[WARN] Telemetry size mismatch: got " << n << " bytes, expected " << TELE_SIZE << endl;
            continue;
        }
        
        // Parse telemetry data
        Telemetry tele{};
        std::memcpy(&tele.timestamp, buf.data(), sizeof(double));
        std::memcpy(&tele.values[0], buf.data() + sizeof(double), TELE_NUM_FLOATS * sizeof(float));
        
        // Update robot data (thread-safe)
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            
            // Update IMU data
            state_rec_.imu.angle_roll = tele.values[0];
            state_rec_.imu.angle_pitch = tele.values[1];
            state_rec_.imu.angle_yaw = tele.values[2];
            state_rec_.imu.acc_x = tele.values[3];
            state_rec_.imu.acc_y = tele.values[4];
            state_rec_.imu.acc_z = tele.values[5];
            state_rec_.imu.angular_velocity_roll = tele.values[6];
            state_rec_.imu.angular_velocity_pitch = tele.values[7];
            state_rec_.imu.angular_velocity_yaw = tele.values[8];
            
            // Update joint data (positions, velocities, torques)
            constexpr int DOF = 12;
            for (int i = 0; i < DOF; i++) {
                state_rec_.joint_data.joint_data[i].position = tele.values[9 + i];
                state_rec_.joint_data.joint_data[i].velocity = tele.values[21 + i];
                state_rec_.joint_data.joint_data[i].torque = tele.values[33 + i];
                state_rec_.joint_data.joint_data[i].temperature = 25.0f; // Default temperature
            }
            
            state_rec_.tick = static_cast<uint32_t>(tele.timestamp * 1000); // Convert to milliseconds
        }
        
        // Call the registered callback
        if (CallBack_) {
            CallBack_(0x0906);
        }
    }
}

RobotData& ReceiverSimulation::GetState() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return state_rec_;
}