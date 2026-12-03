# MID360、海康和 Insta360 X5 联合录制

联录面板运行在采集主机，在同一网页查看三台设备和两路画面。每次录制生成一个
ROS 2 MCAP。海康沿用 Line0 外部触发、半分辨率与 Livox 共享时间戳的采集路径。
X5 使用 2656×1328 可控曝光模式，USB 输出约 30 fps。手动曝光支持快门与 ISO，
默认 1/500 秒、ISO 400。X5 设备时间戳与 MID360 的对齐留给后处理。

## 构建与启动

完整环境、目录结构和设备准备见[仓库首页](../README.md)。将项目放在
`<工作空间>/src/LIV_handhold`，在项目中运行 `./build_joint.sh`，完成后运行
`./run_joint_panel.sh`，用本机浏览器打开 [联录面板](http://127.0.0.1:8765/)。
默认本机 ROS 域为 41，可通过 `JOINT_ROS_DOMAIN_ID` 调整。

本机配置在仓库根目录的 `config/local/`，由首次编译或启动生成并由 Git 忽略；
设备 IP、网卡名和序列号只在这里填写。两个脚本自动加载 `panel.env`，并将该目录的
`mid360.json`、`hik_trigger.yaml` 传给驱动。显式环境变量优先；修改后重启面板即可。
包内 `config/` 仅提供通用模板，重复编译不会覆盖本机配置。

## 联合采集工作台

工作台按桌面浏览器可视高度排成一屏，无需滚动页面查找预览或录制按钮。
默认总览以 X5 双鱼眼为左侧主画面，海康画面和较小的 MID360 点云窗口分列右上、右下；
两路鱼眼保持并排显示。录制控制、时长、磁盘空间与保存路径固定在底部。

- **采集工作台**：默认同时显示三路预览，点击「点云 / 海康 / X5」可进一步放大单路。镜头选择、旋转和点云视角只影响预览。
- **设备设置**：X5 与海康设置并排展示。修改后点击对应的「应用参数」，也可「还原修改」。X5 固定使用 2656 × 1328、约 30 fps；录制与保存期间锁定设备参数和连接操作。
- **数据诊断**：数据质量与两张 IMU 曲线同屏显示，「供电与指标说明」可打开详细说明。帧率、IMU 采样、视频传输与电量指标均属于 X5。
- **录制检查与明细**：点击底部入口查看设备与曝光检查、消息计数和校验结果。明细以对话框显示，可点击「关闭」或按 Esc 返回，不会推走录制按钮。

底部提示不能开始录制的具体原因，所选设备的未应用修改也会阻止开始。长设备提示和保存路径
可悬停查看全文，路径支持复制。服务断连后显示「状态未知」，恢复后自动同步；
关闭网页不会停止正在进行的录制，停止后须等待「已保存」。

## 海康参数与实时点云

在「海康参数」切换手动、自动一次或连续自动曝光及增益，调整曝光时间、自动曝光上下限、
增益、Gamma 与图像缩放。默认输出半分辨率。停录时点击「应用海康参数」，面板重连
海康并显示驱动启动时的读回值。相机拒绝参数时会显示原因并恢复上一次设置。
成功的面板设置保存在 `~/.local/state/liv_handhold/hik-settings.json`
（可用 `JOINT_HIK_SETTINGS_PATH` 指定），`TriggerEnable` 和时间戳仍沿用现场配置。

「MID360 实时点云」支持拖拽旋转、滚轮缩放和重置视角，颜色按反射强度区分。
浏览器每秒最多更新约五次，每帧最多显示 4,096 个抽样点。勾选 MID360 时，原始点云完整进入 MCAP。

## 录制和读回

默认输出 `~/bags/joint/joint_年-月-日_时-分-秒_毫秒/`，使用本机时间，可设置 `JOINT_BAG_DIR`。
同名目录追加序号，已有录制保持原名。
各次录制目录包括一个 `.mcap`、`metadata.yaml` 和 `capture.json`。
顶部「录制」勾选决定写入的设备，默认全部选中；未勾选设备仍可预览，不影响录制就绪。
只检查所选设备的数据；同时选择 MID360 和海康时检查共享时间戳，选择 X5 时等待可独立解码的关键帧。
`capture.json` 的 `devices` 字段记录本次选择，未选择设备的话题不写入 MCAP。
停止录制会排空写入队列、同步磁盘并核对消息计数。所选设备断流、检测到的数据丢失
或写盘异常会显示原因，并保留已写文件。X5 的原始时间间隔告警保留在
`capture.json`，原始样本照常写入。

| 话题 | 内容 |
| --- | --- |
| `/livox/lidar` | Livox CustomMsg 点云及原始 `timebase` |
| `/livox/imu` | ROS IMU 消息和现有时间戳 |
| `/left_camera/image` | 海康 RGB 图像和现有共享时间戳 |
| `/x5/video` | 原始并排双鱼眼编码回调，含 SDK 时间戳、主机接收时间、序号、流标识和解码参数集 |
| `/x5/imu` | SDK 回调批次内的每个 IMU 样本和值，各自原始时间戳及批次的主机接收时间 |
| `/x5/exposure` | SDK 原始回调时间戳和曝光时长 |
| `/x5/session` | 曝光请求和读回、固件及原始标定信息 |

MCAP 日志时间用于按主机接收时间检索。X5 与 MID360 的后处理应使用包内原始时间戳。
`X5Video.data` 保持回调字节原样。`inspect_mcap` 导出时先写首包的
`decoder_config`，再按序拼接收到的原始编码数据。用 `x5_codec` 选择
`h264` 或 `h265` 扩展名。

```bash
source /opt/ros/humble/setup.bash
source ~/handhold_ws/install/local_setup.bash
ros2 bag info /path/to/recording.mcap
ros2 run joint_capture inspect_mcap /path/to/recording.mcap --video /path/to/x5.h264
```

在有 FFmpeg 的机器上执行 `ffmpeg -v error -xerror -i /path/to/x5.h264 -f null -`
验证整段解码。后处理对并排画面分别取从 x=0 与 x=1328 开始的 1328×1328 区域。

## 独立采集入口

退出联录面板后，可以使用已安装的 X5 独立面板和探测工具。

```bash
source /opt/ros/humble/setup.bash
source ~/handhold_ws/install/local_setup.bash
source "${XDG_DATA_HOME:-$HOME/.local/share}/liv_handhold/venv/bin/activate"
ros2 run joint_capture x5_panel
ros2 run joint_capture x5_probe --help
ros2 run joint_capture x5_index /path/to/x5-session
```

独立面板默认保存到 `~/bags/x5/`，可用 `X5_RECORDINGS_DIR` 覆盖。直接采集、
控制探测、实时桥接和索引工具以 `x5_probe`、`x5_controls_probe`、`x5_live`
和 `x5_index` 提供。原独立 X5 工程的启动脚本仍可使用。Qt 面板继续通过
`ros2 launch data_record_ui record_ui.launch.py` 启动，现场可传
`lidar_config:=$HOME/handhold_ws/src/LIV_handhold/config/local/mid360.json`，
并在相机设置中选择 BayerGB8。
