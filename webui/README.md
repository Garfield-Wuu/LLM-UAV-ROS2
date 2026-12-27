# AeroMind WebUI

这是论文实验的本地仿真面板。左栏对照自然语言指令、原始计划、校验结果与拦截原因，中栏显示相机画面和任务阶段，右栏显示遥测、轨迹和系统健康状况。

## 单独查看界面

建议使用 Node.js 22.13+ 的 22.x 版本或 Node.js 24。以下命令从仓库根目录执行。

```bash
cd webui
npm ci
npm run dev
```

打开终端打印的本地地址，默认是 `http://localhost:5173`。页面会尝试连接浏览器所在电脑的 rosbridge 和视频服务器。没有运行 ROS 时仍可查看布局。连接断开时，界面保留上次显示的数据，禁止发送操作，重新连接后不会补发离线输入。

在 `webui/` 下用 `npm run lint` 检查代码，`npm run build` 做 TypeScript 检查并打包到 `dist/`，`npm run preview` 预览构建结果。前端构建不包含 ROS 节点或模型。

## 连接仿真

先按照[项目说明](../README.md)完成 ROS 2 Humble 工作区构建，启动隔离的仿真环境。桥接层需要 `ros-humble-rosbridge-suite`、`ros-humble-web-video-server` 及 ROS 所用 Python 环境中的 `psutil`。另开终端，从仓库根目录启动[桥接节点](../ros2/src/hw_insight/launch/webui_bridge.launch.py)。

```bash
source /opt/ros/humble/setup.bash
cd ros2
source install/setup.bash
ros2 launch hw_insight webui_bridge.launch.py
```

| 浏览器连接 | 用途 |
| --- | --- |
| `ws://localhost:9090` | 订阅计划、检测结果、状态和遥测，发送操作请求 |
| `http://localhost:8080/stream` | 从 web_video_server 读取 AirSim 的 Scene 和 DepthPlanar 画面 |

地址和主题集中在 [topicNames.ts](src/lib/topicNames.ts)。若浏览器与仿真运行在不同系统，先确认浏览器能在本机访问两个端口。请勿将桥接服务暴露至公网。

## 阅读界面时的限制

- ROS bridge 显示连接状态。是否收到控制请求、是否执行成功，需另查后端记录与仿真遥测。模式按钮的高亮表示用户选择，急停按钮只发布消息，不能充当独立安全装置。
- EGO-Planner 视图当前复用 RGB 画面。地图把本地 NED 坐标换算到固定仿真原点，仅用于观察相对轨迹。
- 默认不请求外部底图。如需显示 OpenStreetMap，可在 `webui/.env.local` 中设置 `VITE_OSM_TILES=true` 后重启开发服务器或重新构建。启用后，浏览器会向第三方请求当前视口的地图瓦片。
