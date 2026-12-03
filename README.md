# LIV_handhold · ROS 2 采集工作台

在本机网页中预览、控制并录制 **Livox MID360、海康工业相机和 Insta360 X5**。三种设备默认全部录制，也可勾选其中一种或两种；每次采集保存为一个 ROS 2 MCAP 数据包。

MID360 与海康沿用硬件同步方案；X5 保存双鱼眼编码视频、IMU 和曝光时间戳，与其他设备的时间对齐由后处理完成。

![三设备联合采集数据流：设备 → ROS 2 话题 → 勾选录制 → 本机 MCAP](docs/images/pipeline.png)

## 环境准备

Ubuntu 22.04 x86_64、[ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)。已验证 Insta360 CameraSDK 2.1.1.1、X5 固件 v1.10.7、海康 MV-CU013-A0UC。以下命令使用 Bash。

先安装 ROS 2 和三个 SDK，再安装构建依赖；`build_joint.sh` 只准备 Python 环境并编译，不安装系统软件或 SDK。

```bash
sudo apt update
sudo apt install git build-essential cmake pkg-config python3-colcon-common-extensions \
  python3-venv libavcodec-dev libavutil-dev libswscale-dev libopencv-dev libpcl-dev libapr1-dev \
  ros-humble-ament-cmake-auto ros-humble-ament-lint-auto ros-humble-ament-lint-common \
  ros-humble-cv-bridge ros-humble-pcl-conversions ros-humble-rosidl-default-generators \
  ros-humble-rosbag2 ros-humble-rosbag2-cpp ros-humble-rosbag2-py \
  ros-humble-rosbag2-storage-mcap ros-humble-ros2launch
```

- **Livox SDK2**：按[官方说明](https://github.com/Livox-SDK/Livox-SDK2#installation)编译安装，默认前缀 `/usr/local`。
- **海康 MVS**：从[官网下载](https://www.hikrobotics.com/en/machinevision/service/download/) Linux x86_64 SDK，按随包说明安装，默认目录 `/opt/MVS`。
- **Insta360 CameraSDK**：从[开发者平台](https://www.insta360.com/developer/home)申请 Linux x86_64 SDK，解压到仓库外。默认目录 `~/sdk/CameraSDK`，其中应包含 `include/camera/camera.h` 和 `lib/libCameraSDK.so`。

## 获取与编译

自己创建工作空间的 `src`，将项目放入其中。工作空间可换名字，保持以下结构：

```text
handhold_ws/
├── src/
│   └── LIV_handhold/
│       ├── build_joint.sh       # 准备 Python 环境并编译
│       ├── run_joint_panel.sh   # 启动采集面板
│       └── config/local/       # 自动生成的本机配置，Git 忽略
├── build/                      # 编译生成
├── install/                    # 编译生成
└── log/                        # 编译生成
```

```bash
mkdir -p ~/handhold_ws/src
git clone -b feat.ros2 https://github.com/chenyuwang2020/LIV_handhold.git ~/handhold_ws/src/LIV_handhold
cd ~/handhold_ws/src/LIV_handhold
./build_joint.sh
```

SDK 不在默认位置时，在首次编译前指定实际路径；以后编译会复用已缓存的路径：

```bash
export INSTA360_SDK_DIR=/实际路径/CameraSDK
export MVS_ROOT=/实际路径/MVS
export LIVOX_SDK_ROOT=/实际路径/livox-sdk2
./build_joint.sh
```

脚本自动定位工作空间，只编译联录所需的四个 ROS 2 包，并将 Flask 安装到 `~/.local/share/liv_handhold/venv`（遵循 `XDG_DATA_HOME`）。无需手动 source 环境或构建网页。

首次运行会从通用模板生成 `config/local/`，重复编译或启动不会覆盖已有配置。网卡、设备地址及序列号只填写在这里；可将 SDK 路径和保存目录写入其中的 `panel.env`，启动时显式设置的环境变量优先。该目录已由 `.gitignore` 排除，也不会安装进 ROS 包。

## 设备准备（首次配置）

- **MID360**：连接网线与电源。[官方出厂地址](https://dl.djicdn.com/downloads/Livox/Mid-360/QSG/Livox_Mid-360_Quick_Start_Guide_multi.pdf)为 `192.168.1.1XX`，`XX` 是序列号最后两位；若已改过 IP，以设备实际设置为准。在 `config/local/mid360.json` 中将 `lidar_configs` 的 `ip` 改为实际地址，模板中的 `192.168.1.100` 仅为示例。将电脑对应网卡设为 `192.168.1.50/24`；若更换电脑地址，同步修改 `host_net_info` 中各 IP。用 `ip -br link` 查看网卡名，填入 `config/local/panel.env` 的 `JOINT_LIDAR_INTERFACE`。
- **海康**：通过 USB 连接并接入 Line0 外部触发；同步电路按[原项目接线教程](https://github.com/xuankuzcr/LIV_handhold#33-electronic-connection)搭建。`config/local/hik_trigger.yaml` 默认使用 BayerGB8、640×512 输出，其他型号在本机配置中调整像素格式；单相机可留空 `SerialNumber`，需要指定设备时仅在本机配置填写序列号。曝光和增益可在面板设置。
- **X5**：通过 USB 连接，在相机上选择「安卓手机控制」。使用 2656×1328 双鱼眼、约 30 fps，默认手动曝光 1/500 s、ISO 400。

首次使用 X5，在项目目录配置 USB 权限：

```bash
sudo install -m 644 joint_capture/udev/70-insta360-x5.rules /etc/udev/rules.d/
sudo usermod -aG plugdev "$USER"
sudo udevadm control --reload-rules
```

重新登录使用户组生效，再插拔 X5。日常采集使用普通用户运行。

## 启动与录制

在项目目录执行：

```bash
./run_joint_panel.sh
```

用本机浏览器打开 [http://127.0.0.1:8765](http://127.0.0.1:8765)。面板会自动启动驱动、预览与录制服务。

![联合采集面板，使用模拟图像、点云和状态指标](docs/images/panel-demo.jpg)

*面板示意：图像、点云和状态指标均为模拟数据。*

1. 在顶部设备卡片勾选「录制」，默认全部选中。未勾选设备不写入文件、不阻止录制，连接后仍可预览。
2. 等待所选设备就绪，按需在「设备设置」中修改并应用参数，再点击「开始录制」。
3. 点击「停止录制」，等待「已保存」；「录制检查与明细」显示消息计数和校验结果。

同时选择 MID360 与海康时检查共享时间戳；选择 X5 时检查曝光并等待关键帧。海康仍需外部触发，取消勾选 MID360 不会改变接线或采集模式。录制与保存期间锁定选择和设备参数，预览视角不影响数据。

录制期间保持启动终端运行；关闭网页不会停止录制。退出服务前先停止录制并等待保存完成。首次部署或修改代码后运行 `./build_joint.sh`；修改 `config/local/` 后只需重启面板，日常直接运行 `./run_joint_panel.sh`。

## 数据保存

默认保存到本机 `~/bags/joint`。在启动前设置 `JOINT_BAG_DIR` 可更换根目录，目录需可写：

```bash
JOINT_BAG_DIR=/data/captures ./run_joint_panel.sh
```

每次录制自动建立独立目录，名称使用**本机时间：年-月-日_时-分-秒_毫秒**。同名时追加序号，旧文件不会覆盖：

```text
~/bags/joint/
└── joint_2026-12-03_14-30-05_123/
    ├── joint_2026-12-03_14-30-05_123_0.mcap   # 所选设备的数据；0 为分段序号
    ├── metadata.yaml                        # ROS 2 数据包元信息
    └── capture.json                         # 所选设备、消息计数与校验结果
```

查看某次数据包：

```bash
source /opt/ros/humble/setup.bash
source ~/handhold_ws/install/local_setup.bash
ros2 bag info /path/to/recording
```

话题定义与 X5 视频导出见 [数据说明](joint_capture/README.md#录制和读回)。

录制数据、日志、SDK 和本机配置不提交到仓库，`.gitignore` 已排除常用目录及采集文件格式。仓库中的 `joint_capture/config/` 与 `config/panel.env.example` 仅保留通用模板。

## 来源

基于 [LIV_handhold](https://github.com/xuankuzcr/LIV_handhold) 扩展，硬件装配与接线参考原项目。许可证见 [LICENSE](LICENSE)。
