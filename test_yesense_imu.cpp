// test_yesense_imu.cpp - 简单独立的 Yesense IMU 测试程序
// 特性：
// - 解析命令行参数：端口、波特率、--mock（模拟数据）
// - 更明确的错误提示和退出码
// - 不依赖 ROS，只使用现有的 `YesenseIMU` 驱动类

#include "yesense_driver.hpp"
#include <iostream>
#include <thread>
#include <chrono>
#include <csignal>
#include <atomic>
#include <cstdlib>
#include <iomanip>

static std::atomic<bool> g_shutdown{false};

static void handle_sigint(int) {
    g_shutdown = true;
}

static void print_usage(const char* prog) {
    std::cout << "Usage: " << prog << " [PORT] [BAUD] [--mock]\n"
              << "  PORT   : serial device (default: /dev/yesenseIMU)\n"
              << "  BAUD   : baud rate (default: 460800)\n"
              << "  --mock : run in mock mode (no hardware required)\n";
}

int main(int argc, char** argv) {
    std::string port = "/dev/yesenseIMU";
    int baud = 460800;
    bool mock = false;
    // 默认与驱动保持一致（驱动默认将 Z 轴取反以得到重力方向为负）
    bool invert_accel_z = true;
    int max_rate = 0; // 0 = unlimited (print every parsed frame)

    // 简单命令行解析
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--help" || a == "-h") {
            print_usage(argv[0]);
            return 0;
        }
        if (a.rfind("--max-rate", 0) == 0) {
            // 支持 `--max-rate=10` 或 `--max-rate 10`
            std::string v;
            if (a.size() > 10 && a[10] == '=') v = a.substr(11);
            else if (i + 1 < argc) { ++i; v = argv[i]; }
            try { max_rate = std::stoi(v); } catch(...) { max_rate = 0; }
            if (max_rate < 0) max_rate = 0;
            continue;
        }
        if (a == "--mock") {
            mock = true;
            continue;
        }
        if (a == "--invert-accel-z") {
            invert_accel_z = true;
            continue;
        }
        if (a == "--no-invert-accel-z") {
            invert_accel_z = false;
            continue;
        }
        // 如果看起来像波特率并且在第二个参数位置
        if (i == 1 && argc >= 2 && argv[1][0] == '/') {
            port = argv[1];
            if (argc >= 3) {
                try { baud = std::stoi(argv[2]); } catch(...) {}
            }
            break;
        }
        // 允许直接提供 BAUD 作为第一个参数
        if (i == 1) {
            try { baud = std::stoi(a); continue; } catch(...) {}
        }
    }

    std::signal(SIGINT, handle_sigint);

    std::cout << "Yesense IMU Tester\n";
    std::cout << "Port : " << port << "\n";
    std::cout << "Baud : " << baud << "\n";
    std::cout << "Mode : " << (mock ? "MOCK" : "HARDWARE") << "\n";
    if (max_rate > 0) std::cout << "Max print rate: " << max_rate << " Hz\n";

    if (mock) {
        // 模拟数据循环
        int count = 0;
        auto start = std::chrono::steady_clock::now();
        while (!g_shutdown) {
            auto now = std::chrono::system_clock::now();
            auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count();
            double t = (std::sin(count * 0.01) + 1.0) * 0.5;
            std::cout << "[MOCK] #" << ++count << " ts=" << ms
                      << " ori=" << std::fixed << std::setprecision(6)
                      << t << "," << t/2 << "," << t/3 << "," << 1.0 - t
                      << " acc=" << (t*9.8) << "," << (t*9.8*0.5) << "," << (t*9.8*0.2)
                      << "\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        std::cout << "Mock mode exiting." << std::endl;
        return 0;
    }

    // 使用 YesenseIMU 驱动
    YesenseIMU imu(port, baud);
    imu.setCovariances(0.01, 0.01, 0.01);
    imu.setFrameID("imu_link");
    imu.setInvertAccelZ(invert_accel_z);

    if (!imu.open()) {
        std::cerr << "ERROR: Failed to open serial port '" << port << "'.\n"
                  << "  - 确认设备存在 (ls -l " << port << ")\n"
                  << "  - 若设备在 /dev/ttyACM*，可使用参数指定: ./test_yesense_imu /dev/ttyACM0 460800\n"
                  << "  - 检查 udev 规则或权限 (sudo usermod -aG dialout $USER)。\n";
        return 2;
    }

    std::cout << "Started. Press Ctrl+C to stop." << std::endl;

    // 实时刷新显示：将四元数转为 roll/pitch/yaw 并覆盖终端输出
    auto quatToRPY = [](double qx, double qy, double qz, double qw){
        // 返回 roll, pitch, yaw (rad)
        double sinr_cosp = 2.0 * (qw * qx + qy * qz);
        double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
        double roll = std::atan2(sinr_cosp, cosr_cosp);

        double sinp = 2.0 * (qw * qy - qz * qx);
        double pitch;
        if (std::abs(sinp) >= 1)
            pitch = std::copysign(M_PI / 2.0, sinp);
        else
            pitch = std::asin(sinp);

        double siny_cosp = 2.0 * (qw * qz + qx * qy);
        double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
        double yaw = std::atan2(siny_cosp, cosy_cosp);

        return std::array<double,3>{roll, pitch, yaw};
    };

    int updates = 0;
    double min_interval_ms = 0.0;
    if (max_rate > 0) min_interval_ms = 1000.0 / static_cast<double>(max_rate);
    auto last_output = std::chrono::steady_clock::now() - std::chrono::milliseconds((int)min_interval_ms);
    // 首次清屏并隐藏光标以便覆盖显示
    std::cout << "\033[2J\033[H"; // clear screen + home
    while (!g_shutdown) {
        if (imu.readAndParse()) {
            IMUData d = imu.getIMU();
            IMUPose p = imu.getIMUPose();
            // 如果设置了 max_rate，则按时间窗口限制输出频率
            if (max_rate > 0) {
                auto now = std::chrono::steady_clock::now();
                double elapsed = std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(now - last_output).count();
                if (elapsed < min_interval_ms) {
                    // skip printing this frame
                    continue;
                }
                last_output = now;
            }
            ++updates;

            auto rpy = quatToRPY(d.orientation_x, d.orientation_y, d.orientation_z, d.orientation_w);
            double roll_deg = rpy[0] * 180.0 / M_PI;
            double pitch_deg = rpy[1] * 180.0 / M_PI;
            double yaw_deg = rpy[2] * 180.0 / M_PI;

            // 将角速度从 rad/s 转为 deg/s 以便阅读
            double avx_deg = d.angular_velocity_x * 180.0 / M_PI;
            double avy_deg = d.angular_velocity_y * 180.0 / M_PI;
            double avz_deg = d.angular_velocity_z * 180.0 / M_PI;

            // 输出覆盖（移动到屏幕左上并打印固定格式）
            std::cout << "\033[H"; // move cursor to home
            std::cout << "Yesense IMU Live Monitor\n";
            std::cout << "========================\n";
            std::cout << "Updates: " << updates << "\n";
            auto ts = std::chrono::duration_cast<std::chrono::milliseconds>(d.timestamp.time_since_epoch()).count();
            std::cout << "Timestamp: " << ts << " ms\n";

            std::cout << std::fixed << std::setprecision(3);
            std::cout << "Orientation (deg)   : Roll=" << std::setw(8) << roll_deg
                      << "  Pitch=" << std::setw(8) << pitch_deg
                      << "  Yaw=" << std::setw(8) << yaw_deg << "\n";

            std::cout << "Angular vel (deg/s) : X=" << std::setw(8) << avx_deg
                      << "  Y=" << std::setw(8) << avy_deg
                      << "  Z=" << std::setw(8) << avz_deg << "\n";

            std::cout << "Linear accel (m/s2) : X=" << std::setw(8) << d.linear_acceleration_x
                      << "  Y=" << std::setw(8) << d.linear_acceleration_y
                      << "  Z=" << std::setw(8) << d.linear_acceleration_z << "\n";

            std::cout << "Quaternion (x,y,z,w): " << std::setprecision(6)
                      << d.orientation_x << ", " << d.orientation_y << ", "
                      << d.orientation_z << ", " << d.orientation_w << "\n";

            std::cout << "\nPress Ctrl+C to stop." << std::flush;
        }
        // 50Hz 刷新尝试（睡眠防止 100% CPU）
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    std::cout << "Stopping... total updates=" << updates << std::endl;
    imu.close();
    return 0;
}