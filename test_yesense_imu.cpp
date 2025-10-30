// test_yesense_imu.cpp
#include "yesense_imu.hpp"
#include <iostream>
#include <thread>
#include <chrono>
#include <csignal>  // For signal handling

// Global flag for shutdown
std::atomic<bool> shutdown_flag(false);

// Signal handler for graceful shutdown
void signalHandler(int signum) {
    std::cout << "Interrupt signal (" << signum << ") received. Shutting down..." << std::endl;
    shutdown_flag = true;
}

int main(int argc, char** argv) {
    // Register signal handler for Ctrl+C
    signal(SIGINT, signalHandler);

    // Default parameters (can be overridden via command line if needed)
    std::string port = "/dev/ttyUSB0";
    int baud_rate = 460800;

    if (argc > 1) {
        port = argv[1];
    }
    if (argc > 2) {
        baud_rate = std::stoi(argv[2]);
    }

    // Initialize YesenseIMU
    YesenseIMU imu(port, baud_rate);

    // Set covariances (example values)
    imu.setCovariances(0.01, 0.01, 0.01);

    // Set frame ID
    imu.setFrameID("imu_link");

    // Open the serial port
    if (!imu.open()) {
        std::cerr << "Failed to open IMU on port " << port << std::endl;
        return 1;
    }

    std::cout << "YesenseIMU started. Press Ctrl+C to stop." << std::endl;

    // Main loop: Read and parse at ~200 Hz (adjust as needed)
    while (!shutdown_flag) {
        if (imu.readAndParse()) {
            // Get and print IMU data
            IMUData data = imu.getIMU();
            std::cout << "IMU Data (timestamp: " << std::chrono::duration_cast<std::chrono::milliseconds>(data.timestamp.time_since_epoch()).count() << " ms):" << std::endl;
            std::cout << "  Orientation (x,y,z,w): " << data.orientation_x << ", " << data.orientation_y << ", " << data.orientation_z << ", " << data.orientation_w << std::endl;
            std::cout << "  Angular Velocity (x,y,z): " << data.angular_velocity_x << ", " << data.angular_velocity_y << ", " << data.angular_velocity_z << std::endl;
            std::cout << "  Linear Acceleration (x,y,z): " << data.linear_acceleration_x << ", " << data.linear_acceleration_y << ", " << data.linear_acceleration_z << std::endl;

            // Get and print Pose (optional)
            IMUPose pose = imu.getIMUPose();
            std::cout << "IMU Pose:" << std::endl;
            std::cout << "  Position (x,y,z): " << pose.position_x << ", " << pose.position_y << ", " << pose.position_z << std::endl;
            std::cout << "  Orientation (x,y,z,w): " << pose.orientation_x << ", " << pose.orientation_y << ", " << pose.orientation_z << ", " << pose.orientation_w << std::endl;
        }

        // Sleep to simulate rate (e.g., 5ms for ~200 Hz)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // Close the IMU
    imu.close();
    std::cout << "YesenseIMU stopped." << std::endl;

    return 0;
}