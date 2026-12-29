# JT16 16 线激光雷达 · ROS 2 与 RViz

用一条命令在 RViz 中查看 JT16 点云和六轴 IMU。驱动自动加载出厂角度校准，按 5 Hz 或 10 Hz 选择滤波参数，并在静止时更新陀螺仪零偏。

**[下载运行包 ZIP](https://github.com/FCosx/jt16-ros2/releases/latest/download/JT16-runtime-ros2.zip)** · [快速开始](#快速开始) · [滤波对比](#滤波对比) · [ROS 话题](#ros-话题) · [常见问题](#常见问题)

![RViz 实机截图，左侧显示六轴 IMU 和零偏更新状态，右侧显示 10 Hz 彩色点云与红色离群点](docs/images/rviz-10hz.png)

左侧 IMU 面板并排显示补偿前后的角速度。右侧点云按高度着色，较大的红点是滤波器剔除的点。取消勾选 **SOR removed** 可隐藏红点。

## 快速开始

适用于已在 `/opt/ros` 安装 ROS 2 的 Ubuntu 桌面电脑。Ubuntu 24.04 + Jazzy 和 Ubuntu 22.04 + Humble 共用一个运行包，无需编译。

### 1. 获取程序

[下载 ZIP](https://github.com/FCosx/jt16-ros2/releases/latest/download/JT16-runtime-ros2.zip) 并解压到主目录，确认 `~/JT16-runtime-ros2/README.md` 存在。也可以直接用 Git 克隆到同一位置，二选一即可。

```bash
git clone https://github.com/FCosx/jt16-ros2.git ~/JT16-runtime-ros2
```

### 2. 首次准备

用普通用户打开 Bash 终端运行以下命令。此时可以不接雷达。

```bash
cd ~/JT16-runtime-ros2
bash setup-jt16.sh
```

脚本会补装缺少的依赖、检查串口权限，并离线检查校准文件、RViz 依赖和滤波功能。按终端提示输入 sudo 密码。若本次加入了 `dialout` 组，请**注销 Ubuntu 桌面会话后重新进入，或重启电脑**，仅关闭终端不会刷新权限。

只安装一个 ROS 版本时，脚本自动选择。若同时安装两个版本，在新终端先执行 `source /opt/ros/jazzy/setup.bash` 或 `source /opt/ros/humble/setup.bash`，每个终端只选一个版本。

### 3. 接线与启动

先固定雷达，连接 USB 线，再接通配套电源。以下两个启动命令只运行一个。

| 接线 | 启动到 10 Hz | 保持当前转速 |
| --- | --- | --- |
| DTECH 粗线，Prolific 数据口 | 必接 | 必接 |
| 红蓝细线连接的 FTDI 命令口 | 从 5 Hz 切到 10 Hz 时需要 | 无需连接 |
| 配套 12 V 电源 | 必接 | 必接 |

> 校准文件和默认 USB ID 与本项目使用的雷达及转接器配套。换电脑可以沿用。更换雷达或转接器时，请先查看[常见问题](#常见问题)。

**启动到 10 Hz**

```bash
cd ~/JT16-runtime-ros2
bash show-jt16-10hz.sh
```

脚本先测转速。检测到 5 Hz 时，通过 FTDI 切换到 10 Hz，连续 8 圈确认转速后启动 RViz。已是 10 Hz 时跳过调速。调速设置不会永久写入雷达，断电后需要再次运行。

**按当前转速查看**

```bash
cd ~/JT16-runtime-ros2
bash show-jt16.sh
```

该入口只读取数据，不发送调速指令。要退出或切换模式，先关闭 RViz，或在启动终端按 `Ctrl+C`。

### 4. 查看 IMU 状态

启动后保持雷达静止。每次启动都会重新估计陀螺仪零偏。左侧 IMU 面板底部显示当前状态。

| 面板提示 | 含义 |
| --- | --- |
| 请静止 | 正在收集连续约 20 秒的静止数据。振动或移动可能触发重新计时 |
| 补偿中 · 确认静止 | 已开始补偿，正在确认能否更新零偏 |
| 静止 · 更新零偏 | 持续静止约 5 秒后，程序开始缓慢更新零偏 |
| 补偿中 · 保持零偏 | 暂停更新，继续使用最近一次估计值 |

## 滤波对比

下图用同一帧 10 Hz 数据对比两组参数。左侧沿用 5 Hz 参数，右侧使用 10 Hz 参数。观察虚线框内的细节，局部保留点数从 598 增至 927。

![同一帧 10 Hz 点云在两组滤波参数下的全帧与局部对比](docs/images/filter-10hz.png)

| 自动选择的参数 | 体素边长 | 近邻数 | 离群点阈值 |
| --- | ---: | ---: | ---: |
| 5 Hz | 3 cm | 20 | 2σ |
| 10 Hz | 2 cm | 12 | 3σ |

在这组 160 帧数据中，平均每帧输出点数从 3,335 增至 3,920。重复点覆盖率从 76.7% 升至 96.1%，表示反复出现的原始点在滤波后 1 cm 范围内仍能找到点的比例。可下载[各组参数的实测指标 CSV](docs/filter-10hz.csv)复核。

检查细杆、电线等细节时，可切换 **Raw** 和 **Filtered**，并用 **SOR removed** 查看被剔除的点。原始点云始终保留。

## ROS 话题

| 内容 | 话题 |
| --- | --- |
| 已校准的原始点云 | `/jt16/points` |
| 距离筛选后的点云 | `/jt16/points_range` |
| 体素合并后的点云 | `/jt16/points_voxel` |
| 最终点云 | `/jt16/points_filtered` |
| 离群点滤波剔除的点 | `/jt16/points_rejected` |
| 原始 IMU | `/jt16/imu` |
| 陀螺仪零偏补偿后的 IMU | `/jt16/imu_corrected` |
| 零偏与补偿状态 | `/jt16/gyro_bias`、`/jt16/gyro_bias_state` |
| RViz 的 IMU 面板图像 | `/jt16/imu_panel` |

另开终端，使用与启动终端相同的 ROS 版本，测量点云发布频率。

```bash
cd ~/JT16-runtime-ros2
source ./jt16-env.sh
ros2 topic hz /jt16/points
```

查看 `average rate` 是否接近 5 或 10。按 `Ctrl+C` 停止测量。

## 常见问题

**找不到串口或串口被占用**

运行 `ls -l /dev/serial/by-id/` 查看设备，再用 `id -nG` 检查当前会话是否包含 `dialout`。确认没有另一个驱动或串口工具正在占用设备。

**更换了 USB 转接器**

脚本按 USB ID 查找串口，`ttyUSB0` 和 `ttyUSB1` 的编号变化不影响使用。若转接器改变，在启动终端设置对应路径。将下面的中文占位符换成设备列表中的实际名称。

```bash
export JT16_PORT=/dev/serial/by-id/Prolific数据口名称
export JT16_UART=/dev/serial/by-id/FTDI命令口名称
```

**更换了雷达**

`JT16_factory.bin` 和 `JT16_factory.csv` 只对应原设备。请使用新雷达自己的校准文件。也可以在启动前设置 `export JT16_CORRECTION=/实际路径/校准文件.bin`，保留包内原文件。

**10 Hz 启动失败**

检查 FTDI 命令线是否连接，两个串口是否填反。运行 `bash show-jt16.sh` 可先确认数据线和当前转速。

**一直显示“请静止”**

检查固定方式、桌面振动和 USB 数据连续性。20 秒是连续静止采样时长，实际等待时间可能更长。极慢的匀速转动也可能被误判为静止，初始化时请固定雷达。

## 实测示例

在 Ubuntu 24.04 + ROS 2 Jazzy 的一次 10 Hz 测试中，原始点云发布频率为 9.983 Hz，滤波后为 9.981 Hz。静止计时重置 6 次，约 99 秒后完成初始化。下表是按时间戳配对的 2,707 组角速度均值。

| 轴 | 补偿前（°/s） | 补偿后（°/s） |
| --- | ---: | ---: |
| X | 0.02290 | 0.00151 |
| Y | 0.12232 | −0.00031 |
| Z | 0.15646 | 0.00028 |

零偏补偿只扣除估计的陀螺仪偏移，保留角速度的实时波动和原始加速度。
