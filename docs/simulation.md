# 恢复仿真环境

只读研究结果时运行[离线复核](../experiments/README.md)即可。以下步骤用于还原 Ubuntu 中的仿真工作区，依赖外部项目。先隔离真机链路，检查 ROS 域和 DDS 网络。不要把 WebSocket、相机流或模型服务暴露到公网。

## 工作区布局

示例假设仓库位于 `~/Workspace/Projects/hw-ros2`。同一工作区已有源码时，请沿用当前目录。首次检出可执行以下命令。

```bash
mkdir -p ~/Workspace/Projects
git clone https://github.com/Garfield-Wuu/LLM-UAV-ROS2.git ~/Workspace/Projects/hw-ros2
cd ~/Workspace/Projects/hw-ros2
```

| 组件 | 历史工作区记录 | 放置方式 |
|---|---|---|
| 基础环境 | WSL 2、Ubuntu 22.04、Python 3.10、ROS 2 Humble | 安装 ROS、colcon、rosdep 及相应构建工具 |
| PX4 SITL | [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot) v1.15.2，`4817c061` | 历史目录 `~/px4v1.15.2`，需递归获取对应子模块 |
| XRCE 桥 | [Micro-XRCE-DDS-Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent) v3.0.1，`155cfaaf` | 独立构建，确保终端可找到 `MicroXRCEAgent` |
| PX4 消息 | [px4_msgs](https://github.com/PX4/px4_msgs) 的本机 package.xml 为 2.0.1 | 放在 `ros2/src/px4_msgs` 或预先构建为 underlay。核对消息定义和固件匹配，包版本号不能唯一确定 Git 提交 |
| 视觉与仿真接口 | Windows 侧 Unreal 场景和 [AirSim](https://github.com/microsoft/AirSim) | Ubuntu 侧提供 `airsim_interfaces` 与 `airsim_ros_pkgs`，并应用下方兼容补丁 |
| 语言模型 | Ollama 原生 `/api/chat`，示例模型 `qwen2.5-coder:7b` | 设置 `OLLAMA_HOST` 为含协议的根地址，模型名由 `OLLAMA_MODEL` 或 ROS 参数指定。Groq 可选，通过环境变量 `GROQ_API_KEY` 配置 |

原环境还有 px4_ros_com 和 px4-ros2-interface-lib 1.4.0 的示例包，离线复核不依赖它们。Windows 侧请参考 [AirSim 复现指南](airsim.md)，其中提供 Blocks 快速试跑、UE4 地图接入和 [PX4 配置示例](../setup/airsim/)。仓库不包含原地图、编译输出、虚拟磁盘或模型权重。

## AirSim 和视觉补丁

原 AirSim ROS 包的 CMake 用相对路径寻找 AirLib。沿用原布局时，在仓库根提供 `AirLib/`、`MavLinkCom/`、`cmake/`、`external/rpclib/rpclib-2.3.0/`，在 `ros2/src/` 提供 `airsim_interfaces/` 和 `airsim_ros_pkgs/`。也可在独立的 AirSim 工作区先构建并加载。仅复制 ROS 节点目录会缺少原生库。

[AirSim 补丁](../setup/patches/airsim-ros2.patch) 由原工作区初始压缩包与六月源文件比对生成。相机内参改由相机级 `camera_info` 话题发布，并在 reset 调用正常返回后填写 success。该压缩包未携带可确认的上游提交。补丁以 LF 行尾生成，先在 AirSim 源码根目录检查，若版本、行尾或话题布局不同，请人工比对差异，不强制覆盖。

```bash
# 在含 ros2/src/airsim_ros_pkgs 的源码根目录
patch_file="$HOME/Workspace/Projects/hw-ros2/setup/patches/airsim-ros2.patch"
git apply --check "$patch_file" && git apply "$patch_file"
```

可选视觉链在 `~/YOLO-World` 查找模型。历史记录为 [YOLO-World](https://github.com/AILab-CVC/YOLO-World) `4f70adba` 和子模块 MMYOLO `4d97b3a0`。两个本地改动见 [YOLO-World 补丁](../setup/patches/yolo-world.patch) 和 [MMYOLO 补丁](../setup/patches/mmyolo.patch)。分别在对应仓库根目录用 `git apply --check` 检查后应用。前者修复赋值语法，后者只放宽版本检查，不能据此保证 ABI 兼容。

- 旧环境记录为 PyTorch 2.11.0+cu128、MMEngine 0.10.3、MMDetection 3.0.0、MMYOLO 0.6.0、Transformers 4.36.2。原环境同时能查到 mmcv 2.2.0 与 mmcv-lite 2.0.1 的安装记录，不建议把这份盘点直接当作依赖锁文件。
- 本机权重相对路径为 `weights/yolo_world_v2_s_stage1.pth`，SHA-256 为 `d1c1d7d8611a3b97f74cf813faf911c2e047a6529622621943b4022c679ecce0`。另需在 `clip_tokenizer/` 提供本地 CLIP 模型和分词器。按对应上游说明取得文件。
- 相机名、图像尺寸、深度、内参、坐标帧和时间戳必须与场景对应。见[视觉联调记录](../ros2/src/hw_insight/docs/yolo_world_airsim_online_test.md)。

## 构建与静态检查

先准备上述外部依赖。在分开的工作区构建时，先加载它们的 `install/setup.bash`。下列命令不会启动控制节点。

```bash
source /opt/ros/humble/setup.bash
cd ~/Workspace/Projects/hw-ros2/ros2
rosdep check --from-paths src --ignore-src
colcon build --packages-up-to hw_insight ego_planner
source install/setup.bash
ros2 launch hw_insight uav_sim.launch.py --show-args
ros2 launch hw_insight semantic_perception.launch.py --show-args
```

整理时在原 Ubuntu 已安装的 ROS 依赖上，单独建工作区编译了到 hw_insight 和 ego_planner 的八个包，也检查了四个启动文件的参数。未从空系统重装三方依赖，未复跑飞行。若不启用规划，仍需构建消息包 `traj_utils`。

## 联调顺序

在隔离仿真环境中，按[多终端指南](../ros2/src/hw_insight/README_text_command_test.md)先准备 AirSim 场景、PX4 SITL 和 XRCE Agent。每个 ROS 终端都要加载环境。检查已有进程，避免重复启动 AirSim 桥或向同一话题提供多套控制输入。

1. 主链可选 `uav_sim.launch.py`，`enable_ego_planner` 默认关闭。启用时客户端的 `enable_planner` 应与主链一致，客户端选项本身不会启动规划器。
2. 视觉链另开 `semantic_perception.launch.py`。联用指令桥时用 `publish_target_goal:=false`，避免重复发布规划目标。
3. 需要界面时按 [WebUI 说明](../webui/README.md) 启动独立桥接层。精简入口 `text_command_test.launch.py` 可用 `enable_webui:=true` 加载同一桥，二选一即可。
4. 交互入口为 `ros2 run hw_insight llm_client`。要指定本机推理、跳过菜单，可显式传入下列参数。示例未开启 EGO 规划。

```bash
ros2 run hw_insight llm_client --ros-args \
  -p llm_provider:=ollama -p ollama_host:=http://127.0.0.1:11434 \
  -p ollama_model:=qwen2.5-coder:7b -p parser_mode:=intent -p enable_planner:=false
```

客户端会使用实时遥测，也有自动起飞和确定性指令路径。观察请求不能当成无副作用的连接测试。首次检查请使用 `--show-args` 或离线脚本。场景脚本会重置仿真环境并发出指令，仅在准备好后使用[场景手册](../experiments/scenario_eval/EXPERIMENT_GUIDE.md)。
