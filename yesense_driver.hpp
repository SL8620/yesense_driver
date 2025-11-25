#ifndef YESENSE_DRIVER_HPP // 或者更详细如 PROJECTNAME_PATH_YESENSE_DRIVER_HPP
#define YESENSE_DRIVER_HPP

#include <string>
#include <serial/serial.h>
#include <chrono>
#include <array>
#include <cmath>  // For M_PI
#include <iostream>  // For logging

#include "analysis_data.h"  // Assuming this provides protocol_info_t, g_output_info, analysis_data, etc.

enum PARSE_STATES {
    FIND_HEAD_0,
    FIND_HEAD_1,
    FIND_LENGTH,
    FIND_END
};

// Simple struct to replace sensor_msgs::Imu
struct IMUData {
    std::chrono::system_clock::time_point timestamp;
    double orientation_x = 0.0;  // Quaternion
    double orientation_y = 0.0;
    double orientation_z = 0.0;
    double orientation_w = 1.0;
    double angular_velocity_x = 0.0;
    double angular_velocity_y = 0.0;
    double angular_velocity_z = 0.0;
    double linear_acceleration_x = 0.0;
    double linear_acceleration_y = 0.0;
    double linear_acceleration_z = 0.0;
    std::array<double, 9> linear_acceleration_covariance = {0};
    std::array<double, 9> angular_velocity_covariance = {0};
    std::array<double, 9> orientation_covariance = {0};
    std::string frame_id = "imu_link";
};

// Simple struct to replace geometry_msgs::PoseStamped
struct IMUPose {
    std::chrono::system_clock::time_point timestamp;
    double position_x = 0.0;
    double position_y = 0.0;
    double position_z = 0.0;
    double orientation_x = 0.0;
    double orientation_y = 0.0;
    double orientation_z = 0.0;
    double orientation_w = 1.0;
    std::string frame_id = "imu_link";
};

class YesenseIMU {
public:
    /**
     * Constructor.
     * @param port The serial port (e.g., "/dev/ttyUSB0").
     * @param baud_rate The baud rate (default: 460800).
     * @param buf_size Buffer size for input (default: 1000).
     */
    YesenseIMU(const std::string& port, int baud_rate = 460800, int buf_size = 1000);

    /**
     * Destructor. Closes the serial port if open.
     */
    ~YesenseIMU();

    /**
     * Open the serial port.
     * @return True if opened successfully, false otherwise.
     */
    bool open();

    /**
     * Close the serial port.
     */
    void close();

    /**
     * Read available data from serial, parse it, and update IMU data.
     * @return True if data was successfully parsed and updated, false otherwise.
     */
    bool readAndParse();

    /**
     * Get the latest IMU data.
     * @return The IMUData struct.
     */
    IMUData getIMU() const;

    /**
     * Get the latest IMU pose.
     * @return The IMUPose struct.
     */
    IMUPose getIMUPose() const;

    /**
     * Set covariance values for IMU.
     * @param linear_acceleration_stddev Standard deviation for linear acceleration.
     * @param angular_velocity_stddev Standard deviation for angular velocity.
     * @param orientation_stddev Standard deviation for orientation.
     */
    void setCovariances(double linear_acceleration_stddev, double angular_velocity_stddev, double orientation_stddev);

    /**
     * Set frame ID.
     * @param frame_id The frame ID for IMU (default: "imu_link").
     */
    void setFrameID(const std::string& frame_id);

    /**
     * Configure whether to invert the Z axis of linear acceleration.
     * Some IMUs use NED (down positive) while callers expect ENU (up positive).
     */
    void setInvertAccelZ(bool invert);

private:
    // Internal parsing method
    bool parseData(const std::string& read_data);

    // Update IMU data (internal)
    void updateIMU(const protocol_info_t& imu_data);

    // Quaternion from roll/pitch/yaw (simple implementation without tf)
    struct Quaternion {
        double x, y, z, w;
    };
    Quaternion createQuaternionFromRPY(double roll, double pitch, double yaw);

    // Member variables
    serial::Serial ser_;
    std::string port_;
    int baud_rate_;
    int buf_size_;
    std::string frame_id_ = "imu_link";

    IMUData imu_data_;
    IMUPose imu_pose_;

    double linear_acceleration_stddev_ = 0.0;
    double angular_velocity_stddev_ = 0.0;
    double orientation_stddev_ = 0.0;

    // Whether to invert accel Z when updating IMU data
    bool invert_accel_z_ = true;

    // Parsing state
    PARSE_STATES state_ = FIND_HEAD_0;
    std::string input_buffer_;
    int data_len_ = 0;
};

#endif