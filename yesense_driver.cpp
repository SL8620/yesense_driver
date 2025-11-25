#include "yesense_driver.hpp"

YesenseIMU::YesenseIMU(const std::string& port, int baud_rate, int buf_size)
    : port_(port), baud_rate_(baud_rate), buf_size_(buf_size) {}

YesenseIMU::~YesenseIMU() {
    close();
}

bool YesenseIMU::open() {
    if (ser_.isOpen()) {
        return true;
    }

    try {
        ser_.setPort(port_);
        ser_.setBaudrate(baud_rate_);
        serial::Timeout to = serial::Timeout::simpleTimeout(1000);
        ser_.setTimeout(to);
        ser_.open();
        std::cout << "Serial port " << port_ << " opened at " << baud_rate_ << " baud." << std::endl;
        return true;
    } catch (serial::IOException& e) {
        std::cerr << "Unable to open serial port " << port_ << ": " << e.what() << std::endl;
        return false;
    }
}

void YesenseIMU::close() {
    if (ser_.isOpen()) {
        ser_.close();
        std::cout << "Serial port " << port_ << " closed." << std::endl;
    }
}

bool YesenseIMU::readAndParse() {
    if (!ser_.isOpen()) {
        std::cerr << "Serial port not open. Cannot read." << std::endl;
        return false;
    }

    if (ser_.available()) {
        std::string read_data = ser_.read(ser_.available());
        return parseData(read_data);
    }

    return false;  // No data available
}

bool YesenseIMU::parseData(const std::string& read_data) {
    bool parsed_successfully = false;

    if (input_buffer_.size() > buf_size_) {
        std::cerr << "Input buffer overflow: " << input_buffer_.size() << " > " << buf_size_ << ". Clearing buffer." << std::endl;
        input_buffer_.clear();
        state_ = FIND_HEAD_0;
    }

    for (unsigned int i = 0; i < read_data.size(); ++i) {
        char byte = read_data.at(i);

        switch (state_) {
            case FIND_HEAD_0:
                if (byte == static_cast<char>(0x59)) {
                    input_buffer_.clear();
                    input_buffer_ += byte;
                    state_ = FIND_HEAD_1;
                }
                break;

            case FIND_HEAD_1:
                if (byte == static_cast<char>(0x53)) {
                    input_buffer_ += byte;
                    state_ = FIND_LENGTH;
                } else {
                    state_ = FIND_HEAD_0;
                }
                break;

            case FIND_LENGTH:
                input_buffer_ += byte;
                if (input_buffer_.size() > 7) {  // Wait until length byte is available (assuming protocol structure)
                    unsigned char* len_ptr = reinterpret_cast<unsigned char*>(const_cast<char*>(input_buffer_.data())) + 4;  // Adjust offset if needed
                    data_len_ = *len_ptr;
                    data_len_ += 7;  // Adjust based on protocol
                    state_ = FIND_END;
                }
                break;

            case FIND_END:
                input_buffer_ += byte;
                if (input_buffer_.size() >= static_cast<size_t>(data_len_)) {
                    std::string sentence = input_buffer_.substr(0, data_len_);
                    int result = analysis_data(reinterpret_cast<unsigned char*>(const_cast<char*>(sentence.data())), sentence.size());
                    if (result != analysis_ok) {
                        std::cerr << "analysis_data failed: " << result << std::endl;
                    } else {
                        updateIMU(g_output_info);  // Assuming g_output_info is global or from analysis_data.h
                        parsed_successfully = true;
                    }
                    input_buffer_ = input_buffer_.substr(data_len_);
                    state_ = FIND_HEAD_0;
                }
                break;
        }
    }

    return parsed_successfully;
}

YesenseIMU::Quaternion YesenseIMU::createQuaternionFromRPY(double roll, double pitch, double yaw) {
    // Simple quaternion from Euler angles (roll, pitch, yaw)
    double cy = cos(yaw * 0.5);
    double sy = sin(yaw * 0.5);
    double cp = cos(pitch * 0.5);
    double sp = sin(pitch * 0.5);
    double cr = cos(roll * 0.5);
    double sr = sin(roll * 0.5);

    Quaternion q;
    q.w = cr * cp * cy + sr * sp * sy;
    q.x = sr * cp * cy - cr * sp * sy;
    q.y = cr * sp * cy + sr * cp * sy;
    q.z = cr * cp * sy - sr * sp * cy;
    return q;
}

void YesenseIMU::updateIMU(const protocol_info_t& imu_data) {
    auto now = std::chrono::system_clock::now();

    // Update IMU data
    imu_data_.timestamp = now;
    imu_data_.frame_id = frame_id_;

    Quaternion q = createQuaternionFromRPY(
        imu_data.roll / 180.0 * M_PI, imu_data.pitch / 180.0 * M_PI, imu_data.yaw / 180.0 * M_PI);

    imu_data_.orientation_x = q.x;
    imu_data_.orientation_y = q.y;
    imu_data_.orientation_z = q.z;
    imu_data_.orientation_w = q.w;

    imu_data_.angular_velocity_x = imu_data.angle_x / 180.0 * M_PI;
    imu_data_.angular_velocity_y = imu_data.angle_y / 180.0 * M_PI;
    imu_data_.angular_velocity_z = imu_data.angle_z / 180.0 * M_PI;

    imu_data_.linear_acceleration_x = imu_data.accel_x;
    imu_data_.linear_acceleration_y = imu_data.accel_y;
    // Allow optional inversion of Z axis to convert between NED/ENU conventions
    imu_data_.linear_acceleration_z = invert_accel_z_ ? -imu_data.accel_z : imu_data.accel_z;

    // Update Pose
    imu_pose_.timestamp = now;
    imu_pose_.frame_id = frame_id_;
    imu_pose_.position_x = 0.0;
    imu_pose_.position_y = 0.0;
    imu_pose_.position_z = 0.0;
    imu_pose_.orientation_x = q.x;
    imu_pose_.orientation_y = q.y;
    imu_pose_.orientation_z = q.z;
    imu_pose_.orientation_w = q.w;
}

void YesenseIMU::setInvertAccelZ(bool invert) {
    invert_accel_z_ = invert;
}

IMUData YesenseIMU::getIMU() const {
    return imu_data_;
}

IMUPose YesenseIMU::getIMUPose() const {
    return imu_pose_;
}

void YesenseIMU::setCovariances(double linear_acceleration_stddev, double angular_velocity_stddev, double orientation_stddev) {
    linear_acceleration_stddev_ = linear_acceleration_stddev;
    angular_velocity_stddev_ = angular_velocity_stddev;
    orientation_stddev_ = orientation_stddev;

    imu_data_.linear_acceleration_covariance[0] = linear_acceleration_stddev_;
    imu_data_.linear_acceleration_covariance[4] = linear_acceleration_stddev_;
    imu_data_.linear_acceleration_covariance[8] = linear_acceleration_stddev_;

    imu_data_.angular_velocity_covariance[0] = angular_velocity_stddev_;
    imu_data_.angular_velocity_covariance[4] = angular_velocity_stddev_;
    imu_data_.angular_velocity_covariance[8] = angular_velocity_stddev_;

    imu_data_.orientation_covariance[0] = orientation_stddev_;
    imu_data_.orientation_covariance[4] = orientation_stddev_;
    imu_data_.orientation_covariance[8] = orientation_stddev_;
}

void YesenseIMU::setFrameID(const std::string& frame_id) {
    frame_id_ = frame_id;
    imu_data_.frame_id = frame_id;
    imu_pose_.frame_id = frame_id;
}