cmake_minimum_required(VERSION 3.10)
project(YesenseIMUProject)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(test_yesense_imu
    analysis_data.c
    yesense_driver.cpp 
    test_yesense_imu.cpp
)

target_include_directories(test_yesense_imu PRIVATE .)

# 直接链接serial库（最常见的方式）
target_link_libraries(test_yesense_imu PRIVATE serial)