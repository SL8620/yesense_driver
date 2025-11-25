# Yesense IMU Driver — 测试与工具

本仓库包含一个轻量的、独立的 Yesense IMU 驱动与测试程序，用于通过串口读取设备帧并在终端实时显示姿态、角速度与线加速度。此 README 以中文编写，提供构建、运行、配置和调试指导。

**项目结构**
- `yesense_driver.hpp` / `yesense_driver.cpp` : 驱动核心（串口打开、帧解析、IMU 数据结构）
- `test_yesense_imu.cpp` : 独立测试程序（非 ROS）——支持 `--mock`、`--max-rate`、`--invert-accel-z` 等选项
- `analysis_data.*` : 协议解析相关代码/定义
- `CMakeLists.txt` / `build/` : CMake 构建系统与输出目录

**先决条件**
- Linux 系统（已在 x86_64 上测试）
- 编译工具链：`cmake`、`make`、`g++`
- 若用真实设备：权限访问串口（将用户加入 `dialout` 组或使用 `sudo`）

示例安装必要工具（Ubuntu）：
```bash
sudo apt update
sudo apt install build-essential cmake git
```

**构建**
```bash
cd /home/robot/codeSpace/Drivers/yesense
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

生成的可执行文件：`
build/test_yesense_imu`

**运行（常见）**
- 使用默认设备名（仓库中默认为 `/dev/yesenseIMU`，通常由 udev 规则创建）和 460800 波特：
```bash
./test_yesense_imu /dev/yesenseIMU 460800
```
- 指定真实节点（例如设备位于 `/dev/ttyACM0`）：
```bash
./test_yesense_imu /dev/ttyACM0 460800
```

**可用选项（test_yesense_imu）**
- `--mock` : 使用模拟数据（无硬件）。
- `--invert-accel-z` / `--no-invert-accel-z` : 设置是否对设备的 Z 轴加速度取反（针对 NED/ENU 坐标差异）。
- `--max-rate=N` 或 `--max-rate N` : 主机端限频，将屏幕输出限制为 N 次/秒（不改变设备内部采样率，未打印的帧仍会被解析）。设置 `N=0` 表示无限制。

示例：限制显示到 10Hz 并使用系统 udev 名称：
```bash
./test_yesense_imu /dev/yesenseIMU 460800 --max-rate 10
```

**关于采样频率（能否改为 200Hz）**
- 我们在 `yesense_ros_driver` 中看到 `yesense_imu_node.cpp` 使用 `ros::Rate r(200)`，但它并未通过串口发送设备配置命令。也就是说该 ROS 节点只是以 200Hz 的速率发布从串口读取到的帧（或尝试以该速率循环），并不一定改变设备固件内部的输出频率。
- 若要真正把设备内部采样/输出改为 200Hz，需要：
  - 设备固件支持通过串口命令修改输出频率；
  - 厂商协议或 SDK 中的命令字节；
  - 在驱动中实现“下发命令并确认”的逻辑。
- 如果没有协议文档，替代方案是“主机端限频/降采样”（已实现 `--max-rate`），或在主机端按需平均/合并帧以减小上层处理负载。

**udev 规则（建议）**
如你希望设备在插入时自动创建稳定的节点名（例如 `/dev/yesenseIMU`），可在 `/etc/udev/rules.d/99-yesense-cdc-acm.rules` 中添加：
```
SUBSYSTEM=="tty", ATTRS{idVendor}=="5953", ATTRS{idProduct}=="5543", MODE:="0666", SYMLINK+="yesenseIMU"
```
添加后运行：
```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

**调试与验证**
- 若出现 “无法打开串口” 错误，请检查：
  - 设备节点是否存在：`ls -l /dev/ttyACM* /dev/yesenseIMU`
  - 权限：`groups`、`sudo usermod -aG dialout $USER`（重新登录生效）
- 测量主机端接收到的帧率：运行 5 秒并统计输出中的 `Timestamp:` 行数。



**示例问题与 FAQ**
- Q: 输出的 Z 轴为负是错误吗？
  - A: 不是错误，通常是坐标系（NED vs ENU）导致。我们已在驱动/测试程序加上 `invert_accel_z` 以适配你的期望。

**贡献与许可**
- 你可以自由修改/扩展本代码以适配你们系统。提交 PR 或 Issue 请包含运行环境与重现命令。
