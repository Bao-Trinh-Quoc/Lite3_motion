/// @file receiver.h
/// @author vinh_nguyen
///@brief Header for receiver class udp robot data comunicate with simulation
/// @file receiver.h
/// @author vcb (www.deeprobotics.cn)
/// @brief Header for Receiver class - UDP robot data reception
/// @version 0.2
/// @date 2025-09-01
/// @copyright Copyright (c) 2025

#ifndef RECEIVER_SIMULATION_H_
#define RECEIVER_SIMULATION_H_

#include <iostream>
#include <cmath>
#include <stdint.h>
#include <array>
#include <thread>
#include <unistd.h>
#include <time.h>
#include <chrono>
#include <sys/timerfd.h>
#include <sys/epoll.h>
#include <functional>
#include <atomic>
#include <mutex>

#include "robot_types.h"

/// @brief This class is used for receiving data from the robot via UDP.
class ReceiverSimulation {
private:
    RobotData state_rec_;  ///< The received robot state data.
    
    int recv_sock_;        ///< UDP receive socket
    std::thread work_thread_;  ///< Worker thread for receiving data
    std::atomic<bool> is_running_;  ///< Flag to control the worker thread
    std::mutex data_mutex_; ///< Mutex to protect state_rec_
    
    /// @brief Keep receiving data.
    void Work();
    
    /// @brief CallBack function pointer.
    /// @param int Instruction type, only 0x0906.
    std::function<void(int)> CallBack_;

public:
    /// @brief Registering Callbacks.
    /// @param CallBack Callback function to be called when data is received
    void RegisterCallBack(std::function<void(int)> CallBack) {
        CallBack_ = std::move(CallBack);
    }
    
    /// @brief Construct a new Receiver object.
    ReceiverSimulation();
    
    /// @brief Start the receiving process.
    void StartWork();
    
    /// @brief Stop the receiving process.
    void StopWork() {
        is_running_ = false;
        if (work_thread_.joinable()) {
            work_thread_.join();
        }
    }
    
    /// @brief Destroy the Receiver object.
    ~ReceiverSimulation();
    
    /// @brief Get the received robot state data.
    /// @return RobotData& The reference of the received robot state data.
    RobotData& GetState();
    
    /// @brief Check if receiver is running
    /// @return bool True if receiver is actively running
    bool IsRunning() const {
        return is_running_.load();
    }
};

#endif  ///< RECEIVER_H_