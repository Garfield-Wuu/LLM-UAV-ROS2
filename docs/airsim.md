# AirSim 无人机仿真复现指南

**先用 Blocks 验证场景，再接入 PX4 和 ROS 2。** 只想在 Windows 看仿真效果，完成第 1 步即可。要修改地图，继续第 2、3 步。要联调论文项目，可从第 1 步直接跳到第 4 步，最后按第 5 步核对场景坐标。全程使用隔离的仿真网络，断开真机和实际飞控。

本指南根据原工程、构建缓存、运行日志和实验配置整理。仓库提供两个配置示例和生成脚本。地图、模型、安装包和第三方课程资料需另行取得。原关卡中手动摆放的物体和各项场景编辑无法靠配置文件完整还原。

## 1　先验证 Windows 能跑仿真

1. 打开微软 [AirSim v1.8.1 Windows 发布页](https://github.com/microsoft/AirSim/releases/tag/v1.8.1-windows)，下载 [Blocks.zip](https://github.com/microsoft/AirSim/releases/download/v1.8.1-windows/Blocks.zip)（发布清单为 259,463,081 字节）。完整解压到本地短路径。此路线不需要安装 UE 编辑器。
2. 按 [AirSim 配置说明](https://microsoft.github.io/AirSim/settings/) 检查已有的 `settings.json`。如果 Windows 的“文档”里已有 AirSim 配置，先在别处留一份。把仓库里的 [blocks-simpleflight.json](../setup/airsim/blocks-simpleflight.json) 复制到实际的“文档”文件夹下的 `AirSim` 子目录，副本改名为 `settings.json`。可在资源管理器地址栏输入 `shell:Personal` 找到重定向后的“文档”。避免文件名变成 `settings.json.json`。
3. 按发布页说明启动解压后的 `run.bat`。若询问是否使用汽车，选否。应当进入 Blocks 场景，出现无人机，且不会等 PX4 连接。若仍在等 TCP 4560，检查启动参数 `-settings`、可执行文件附近及工作目录有没有优先加载的旧配置。
4. 关闭场景后再切换配置。这个测试使用 [SimpleFlight](https://microsoft.github.io/AirSim/simple_flight/) 配置，只验证场景和插件能启动。论文实验使用的是 PX4。

**中文视频教程**　[第一课 · AirSim、PX4 和 QGC 从零搭建](https://www.bilibili.com/video/BV1tRZHYZEkW/)　·　[第三课 · ROS 2 联动](https://www.bilibili.com/video/BV1XA5czgELa/)

## 2　需要编辑关卡时，搭建 UE4 工程

| 组件 | 选择依据 |
|---|---|
| Unreal Engine **4.27.2** | 两个工程的运行日志均记录构建号 18319896。通过 [Epic Games Launcher](https://www.unrealengine.com/download) 安装 4.27 系列，避免就地转换到 UE5。 |
| Visual Studio 2022 | [微软 Windows 构建说明](https://microsoft.github.io/AirSim/build_windows/) 和当时的构建脚本均指向 VS 2022。选择 C++ 桌面开发、Windows 10 SDK 10.0.19041、.NET Framework SDK。生成工具若要求旧版 MSVC，按所报工具集补装。 |
| CMake **3.31.6** | Windows rpclib 构建缓存记录了这个版本。[版本入口](https://discourse.cmake.org/t/cmake-3-31-6-available-for-download/13629)。旧课程提到的 4.0 是排错建议，无须一开始就升级。 |
| Microsoft AirSim **v1.8.1-windows** | [Windows 标签](https://github.com/microsoft/AirSim/tree/v1.8.1-windows) · [源码 ZIP](https://github.com/microsoft/AirSim/archive/refs/tags/v1.8.1-windows.zip)。不要误选同名的 Linux 发布包或新版 Project AirSim。 |

在 VS 2022 的 **x64 Native Tools Command Prompt** 中打开空的开发目录，执行以下命令。若已下载源码 ZIP，解压后直接在含 `build.cmd` 的目录运行最后两行。

```bat
git -c core.autocrlf=false clone --depth 1 --branch v1.8.1-windows https://github.com/microsoft/AirSim.git AirSim
cd AirSim
cmake --version
build.cmd
```

检查 `Unreal\Plugins\AirSim` 和 `Unreal\Environments\Blocks`。打开 `Blocks.sln`，缺失时右键 `Blocks.uproject` 生成 Visual Studio 工程文件。选择 Blocks 为启动项目，使用 **Development Editor / Win64**（也可用 DebugGame Editor），构建并运行，在编辑器里点击 Play。[Blocks 图文说明](https://microsoft.github.io/AirSim/unreal_blocks/)

**旧课程包和官方源码的差异**　课程包修改了 `build.cmd`，从本地读取 rpclib 2.3.0、Eigen 3.3.7 和 car_assets 三个压缩包。[官方脚本](https://github.com/microsoft/AirSim/blob/v1.8.1-windows/build.cmd) 会在线获取依赖。下载报错时先确认失败的是哪个依赖，避免混用两套脚本。

课程第六课的 Blocks 工程还在 `SimHUD.cpp` 的 `BeginPlay` 中增加了防重复初始化的判断。CityPark 工程使用官方实现。恢复单机仿真时先用官方版本。

## 3　找回地图并接入插件

优先从 [Fab 官方流程](https://dev.epicgames.com/documentation/en-us/fab/purchasing-and-downloading-assets-in-fab) 获取。登录 Epic 账号，先查看资源库。若没有，打开产品页确认许可并加入库。回到 Epic Games Launcher → Unreal Engine → Library → Fab Library，刷新后按资产类型创建项目或添加到已有项目，选择 **4.27**。若没有兼容选项，先用 Blocks。

| 原工程 | 重新获取与用途 |
|---|---|
| CityParkEnvironmentCollec | [SilverTm · City Park Environment Collection](https://www.fab.com/listings/11cc2abb-126c-4452-9fe4-6f2381d96544) 的完整版。运行日志指向 `/Game/CityPark/Maps/Showcase`。另有原版 `Showcase_NotOptimized`，带 `_AirSimTest` 的本地变体未保留。 |
| Blocks | 源码自带 `/Game/FlyingCPP/Maps/FlyingExampleMap`。原关卡有过编辑，标准版只能作为起点。 |
| 车辆与人物 | [Vehicle Variety Pack Volume 2](https://www.fab.com/listings/591e3b3f-9d49-4cd2-8e28-d471c1a10cab) 和 [Paragon Twinblast](https://www.fab.com/listings/9fa88852-5711-42e1-94fa-2491498a64da)。两个工程都出现相应资源目录。仅凭目录无法判定每个场景实际摆放了哪些模型。 |
| SuperGridStarterpack | [SuperGrid Starter Pack](https://www.fab.com/listings/a6ab4843-7c8a-47d1-912c-fc1c3553df23)，原默认关卡为 StarterTutorial。 |
| GuangZhouCity | 原默认关卡为 `/Game/Map/City_Main`，未找到可核实的同源包。只验证城市仿真可用第 1 步发布页的 AirSimNH 或 CityEnviron。它们是不同的预编译场景。 |

参照 [AirSim 自定义场景教程](https://microsoft.github.io/AirSim/unreal_custenv/)，在新建的工程副本中操作。

1. 先用 UE 4.27.2 打开地图，确认材质和关卡加载正常。纯蓝图项目若需生成 VS 工程，可按教程新建一个空 C++ 类，保存并关闭编辑器。
2. 将构建好的 `Unreal\Plugins\AirSim` 放到目标工程的 `Plugins\AirSim`，确认插件已启用。按照官方示例为当前项目添加依赖，保留自己的模块名。重新生成工程并构建。
3. 打开目标关卡，在 World Settings 的 **GameMode Override** 选 **AirSimGameMode**，在空旷地面上方放好 PlayerStart，保存并 Play。运行日志应显示 `Game class is 'AirSimGameMode'`。原 CityPark 的全局配置仍写 ThirdPersonGameMode，但运行日志是 AirSimGameMode，只复制 INI 会漏掉关卡设置。
4. 如深度相机大面积恒定在约 1 米，先用同相机配置对比 Blocks，再在 CityPark 副本中暂时禁用 PostProcessVolume 对比原始深度。2026 年 6 月的排查中，此操作曾恢复 AirSim 直接输出的深度，ROS 链路仍需单独验证。再检查出生点、相机是否穿模和碰撞情况。

## 4　接回 PX4 和 ROS 2

原组合为 WSL 2、Ubuntu 22.04、ROS 2 Humble、PX4 SITL v1.15.2 和 Micro-XRCE-DDS-Agent v3.0.1。先按[仿真依赖与构建说明](simulation.md)准备工作区。Ubuntu 侧 AirSim ROS 桥的具体上游提交未能确认，应用[项目兼容补丁](../setup/patches/airsim-ros2.patch)前先核对源码和话题布局。

### 配置主机地址

[PX4 模板](../setup/airsim/px4-wsl2.template.json) 保留实际实验使用的传感器、相机与端口设置，`Vehicles.PX4.LocalHostIp` 需要填写 **Windows 侧 WSL 虚拟网卡的 IPv4 地址**。默认 NAT 模式下，在 WSL 执行以下命令，再与 Windows 的 `ipconfig` 核对。镜像网络下不要照搬 NAT 网关，参见[微软网络说明](https://learn.microsoft.com/windows/wsl/networking)和 [AirSim WSL 2 说明](https://microsoft.github.io/AirSim/px4_sitl_wsl2/)。

```bash
ip route show default
export PX4_SIM_HOST_ADDR="$(ip route show default | awk 'NR==1 {print $3}')"
echo "$PX4_SIM_HOST_ADDR"
```

核对后，在 WSL 的仓库根目录运行[生成脚本](../setup/airsim/prepare_settings.py)。脚本只替换模板中的 `LocalHostIp`，仅接受私有 IPv4 地址，拒绝覆盖已有文件，不访问网络。也可手动编辑模板的副本。

```bash
mkdir -p "$HOME/.config/airsim"
python3 setup/airsim/prepare_settings.py "$PX4_SIM_HOST_ADDR" "$HOME/.config/airsim/settings.json"
```

关闭场景，备份第 1 步的配置。将生成的文件复制到 Windows “文档”内的 `AirSim\settings.json`。启动 PX4 和 ROS 桥的终端都要导出相同的 `PX4_SIM_HOST_ADDR`，重启 WSL 后需要复核。保留防火墙，连接不通时先检查监听、地址和端口，仅在必要时对可信仿真对端授权。

| 项目 | 原实验记录 |
|---|---|
| 载具 | `PX4`、PX4Multirotor、SteppableClock、LockStep 开、UseSerial 关 |
| 仿真链路 | AirSim 监听 TCP 4560，PX4 SITL 连接。AirSim API 默认 TCP 41451。 |
| MAVLink | `ControlIp=remote`，AirSim 本地 UDP 14030，对端 14280。与运行日志及原 PX4 包的 onboard payload 端口吻合。官方通用例子的 14540 / 14580 是另一组，先核对 PX4 实际配置。 |
| 相机 | `CameraDepth1`，Scene 和 DepthPlanar 均为 640 × 360、水平视场角 90°。机身相对位置为 (0.4, 0, -0.08) 米，Lidar 关闭。 |
| 桥接 | Micro XRCE-DDS Agent 使用 UDP 8888。 |

### 分终端联调

先按[构建与静态检查](simulation.md#构建与静态检查)确认启动文件可以加载。Windows 侧使用刚生成的 PX4 配置启动场景或点击 Play，日志应显示等待 TCP 4560 连接。随后在 WSL 分别打开三个终端，每个终端保留运行。

**终端 A · PX4 SITL**　先按上面的步骤导出 `PX4_SIM_HOST_ADDR`。以下示例把 PX4 和论文仓库放在 WSL 的 `~/Workspace/Projects`，已有安装请使用实际路径。

```bash
cd ~/Workspace/Projects/px4v1.15.2 && make px4_sitl_default none_iris
```

**终端 B · DDS 桥**

```bash
MicroXRCEAgent udp4 -p 8888
```

**终端 C · ROS 2**　先导出与终端 A 相同的 `PX4_SIM_HOST_ADDR`。若使用其他版本的 AirSim ROS 桥，核对其 `host_ip` 参数来源。

```bash
source /opt/ros/humble/setup.bash
source ~/Workspace/Projects/hw-ros2/ros2/install/setup.bash
ros2 launch hw_insight uav_sim.launch.py
```

### 检查图像和里程计

主启动文件含控制节点和 AirSim 桥，不要重复启动桥。另开已加载 ROS 环境的终端逐条检查，连续统计用 Ctrl+C 结束。两路图像应持续更新，相机信息应对应 640 × 360，里程计应有新消息。不要用会起飞或重置场景的客户端做连通性测试。

```bash
ros2 topic hz /airsim_node/PX4/CameraDepth1/Scene
ros2 topic hz /airsim_node/PX4/CameraDepth1/DepthPlanar
ros2 topic echo --once /airsim_node/PX4/CameraDepth1/camera_info
ros2 topic echo --once /airsim_node/PX4/odom_local_ned
```

## 5　复建论文场景

[原场景参数](../experiments/scenario_eval/scenarios.yaml) 给出了采样区、检查点、任务和边界。园区违停检测的 UE 起点 XY 为 (3300, 11230) cm，水库禁入区检测为 (3250, 4000) cm。两者巡航高度均为 6 m。坐标是手动摆放的参考，脚本不会用 `home_ue_cm` 自动移动出生点。

重建时先确认地图朝向、地面高度和 PlayerStart，再放置车辆、人员与障碍物。原坐标轴对齐时，相对水平米数为 UE 坐标与起点的厘米差除以 100，换图或旋转地图后重算。即使传感器和话题正常，也不能据此认定与原论文实验逐次相同。

[实验手册](../experiments/scenario_eval/EXPERIMENT_GUIDE.md)包含场景运行步骤。场景脚本会重置仿真并发送控制指令。整理本指南时核对了原工程与记录，未从零重装 UE 或复飞实验。
