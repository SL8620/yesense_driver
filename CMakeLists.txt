cmake_minimum_required(VERSION 3.10)
project(YesenseIMUProject)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 设置 CMake 模块路径，帮助 find_package 找到自定义安装的库
set(CMAKE_PREFIX_PATH "/tmp/usr/local${CMAKE_PREFIX_PATH}")  # 添加安装路径

# 查找 serial 库
find_package(serial REQUIRED)

add_executable(test_yesense_imu
    analysis_data.c
    yesense_driver.cpp 
    test_yesense_imu.cpp
)

target_include_directories(test_yesense_imu PRIVATE .)

# 直接链接serial库（最常见的方式）
target_link_libraries(test_yesense_imu serial)
