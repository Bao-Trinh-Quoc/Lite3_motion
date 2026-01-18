import socket
import struct
import time

# Địa chỉ IP và port của máy chạy main.cpp
UDP_IP = "127.0.0.1"  # hoặc "127.0.0.1" nếu chạy cùng máy
UDP_PORT = 43897          # Port nhận dữ liệu trong SDK

# Định nghĩa dữ liệu mẫu
CODE = 0x0906
tick = 1

imu_data = [0.0] * 9           # 9 float: acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z, rpy_x, rpy_y, rpy_z
joint_data = [0.0] * 48        # 48 float: joint positions/velocities
contact_force = [0.0] * 12     # 12 double: contact forces

# Đóng gói dữ liệu theo định dạng SDK yêu cầu
# '<II9f48f12d' = Little-endian, 2 uint32, 9 float, 48 float, 12 double
data = struct.pack('<I9f48f12d', tick, *imu_data, *joint_data, *contact_force)

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

while True:
    sock.sendto(data, (UDP_IP, UDP_PORT))
    print(f"Sent robot data to {UDP_IP}:{UDP_PORT}")
    time.sleep(0.05)  # gửi mỗi 50ms