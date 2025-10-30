// test_yesense_imu.cpp
#include "yesense_driver.hpp"
#include <iostream>
#include <thread>
#include <chrono>
#include <csignal>
#include <atomic>
#include <unistd.h>  // 用于Linux系统调用

// 全局关机标志
std::atomic<bool> shutdown_flag(false);

// 信号处理函数
void signalHandler(int signum) {
    std::cout << "\nInterrupt signal (" << signum << ") received. Shutting down..." << std::endl;
    shutdown_flag = true;
}

// Linux/macOS ANSI转义序列定义 [1,3](@ref)
#define CLEAR_SCREEN() printf("\033[2J")
#define CLEAR_LINE() printf("\033[2K")
#define MOVE_CURSOR(x, y) printf("\033[%d;%dH", (y), (x))
#define CURSOR_HOME() printf("\033[H")
#define HIDE_CURSOR() printf("\033[?25l")
#define SHOW_CURSOR() printf("\033[?25h")
#define SAVE_CURSOR() printf("\033[s")
#define RESTORE_CURSOR() printf("\033[u")

// 清除从当前光标位置到屏幕末尾的内容
#define CLEAR_TO_END() printf("\033[J")

int main(int argc, char** argv) {
    // 注册Ctrl+C信号处理
    signal(SIGINT, signalHandler);

    // 默认参数
    std::string port = "/dev/ttyACM2";  // Linux下常见的IMU设备
    int baud_rate = 460800;

    // 解析命令行参数
    if (argc > 1) {
        port = argv[1];
    }
    if (argc > 2) {
        baud_rate = std::stoi(argv[2]);
    }

    // 初始化YesenseIMU
    YesenseIMU imu(port, baud_rate);

    // 设置参数
    imu.setCovariances(0.01, 0.01, 0.01);
    imu.setFrameID("imu_link");

    // 打开串口
    if (!imu.open()) {
        std::cerr << "Failed to open IMU on port " << port << std::endl;
        return 1;
    }

    std::cout << "YesenseIMU started on " << port << " at " << baud_rate << " baud." << std::endl;
    std::cout << "Press Ctrl+C to stop." << std::endl;
    
    // 等待一下让用户看到启动信息
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 清屏并设置显示 [3](@ref)
    CLEAR_SCREEN();
    CURSOR_HOME();
    HIDE_CURSOR();

    int updateCount = 0;
    auto startTime = std::chrono::steady_clock::now();

    // 主循环
    while (!shutdown_flag) {
        // 移动光标到固定位置显示信息
        MOVE_CURSOR(1, 1);
        std::cout << "Yesense IMU Monitor - Update #: " << ++updateCount;
        CLEAR_TO_END();  // 清除该行剩余内容
        
        MOVE_CURSOR(1, 2);
        auto currentTime = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(currentTime - startTime);
        std::cout << "Running Time: " << elapsed.count() << " seconds";
        CLEAR_TO_END();
        
        MOVE_CURSOR(1, 3);
        std::cout << "Press Ctrl+C to exit";
        CLEAR_TO_END();
        
        MOVE_CURSOR(1, 4);
        std::cout << "==========================================";
        CLEAR_TO_END();

        if (imu.readAndParse()) {
            // 获取IMU数据
            IMUData data = imu.getIMU();
            
            // 显示IMU数据（固定位置）
            MOVE_CURSOR(1, 6);
            std::cout << "IMU Data:";
            CLEAR_TO_END();
            
            MOVE_CURSOR(1, 7);
            std::cout << "  Timestamp: " 
                     << std::chrono::duration_cast<std::chrono::milliseconds>(
                         data.timestamp.time_since_epoch()).count() << " ms";
            CLEAR_TO_END();
            
            MOVE_CURSOR(1, 8);
            std::cout << "  Orientation (x,y,z,w): " 
                     << data.orientation_x << ", " << data.orientation_y << ", " 
                     << data.orientation_z << ", " << data.orientation_w;
            CLEAR_TO_END();
            
            MOVE_CURSOR(1, 9);
            std::cout << "  Angular Velocity (x,y,z): " 
                     << data.angular_velocity_x << ", " << data.angular_velocity_y << ", " 
                     << data.angular_velocity_z;
            CLEAR_TO_END();
            
            MOVE_CURSOR(1, 10);
            std::cout << "  Linear Acceleration (x,y,z): " 
                     << data.linear_acceleration_x << ", " << data.linear_acceleration_y << ", " 
                     << data.linear_acceleration_z;
            CLEAR_TO_END();

            // 显示Pose数据
            IMUPose pose = imu.getIMUPose();
            MOVE_CURSOR(1, 12);
            std::cout << "IMU Pose:";
            CLEAR_TO_END();
            
            MOVE_CURSOR(1, 13);
            std::cout << "  Position (x,y,z): " 
                     << pose.position_x << ", " << pose.position_y << ", " << pose.position_z;
            CLEAR_TO_END();
            
            MOVE_CURSOR(1, 14);
            std::cout << "  Orientation (x,y,z,w): " 
                     << pose.orientation_x << ", " << pose.orientation_y << ", " 
                     << pose.orientation_z << ", " << pose.orientation_w;
            CLEAR_TO_END();
        }

        // 刷新输出
        fflush(stdout);
        
        // 控制刷新率（约20Hz）
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    // 清理：显示光标并恢复终端设置
    SHOW_CURSOR();
    CLEAR_SCREEN();
    CURSOR_HOME();
    
    std::cout << "YesenseIMU stopped." << std::endl;
    std::cout << "Total updates: " << updateCount << std::endl;

    // 关闭IMU
    imu.close();

    return 0;
}