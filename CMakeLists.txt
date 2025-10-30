# CMakeLists.txt
cmake_minimum_required(VERSION 3.10)
project(YesenseIMUProject)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)

# Find serial library (assuming it's installed system-wide)
find_package(serial REQUIRED)

# Add executable
add_executable(test_yesense_imu
    analysis_data.c
    yesense_driver.cpp
    test_yesense_imu.cpp
    # Add analysis_data.cpp if it's a separate source file
    
)

# Include directories (adjust if needed for analysis_data.h)
target_include_directories(test_yesense_imu PRIVATE .)

# Link libraries
target_link_libraries(test_yesense_imu serial)