"""
webui_bridge.launch.py
──────────────────────
启动 WebUI 所需的所有 ROS 2 桥接服务：
  1. rosbridge_server  — WebSocket JSON 桥 (port 9090)
  2. web_video_server  — MJPEG HTTP 视频流 (port 8080)
  3. webui_state_bridge — topic 格式适配器
  4. system_health_publisher — 系统健康状态聚合

用法（在完整系统之外单独启动 WebUI 桥）：
  ros2 launch hw_insight webui_bridge.launch.py

如需在其他启动文件中包含此桥接层：
  IncludeLaunchDescription(PythonLaunchDescriptionSource(
      os.path.join(get_package_share_directory('hw_insight'), 'launch', 'webui_bridge.launch.py')
  ))
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    rosbridge_port_arg = DeclareLaunchArgument(
        'rosbridge_port', default_value='9090',
        description='WebSocket port for rosbridge_server',
    )
    video_port_arg = DeclareLaunchArgument(
        'video_port', default_value='8080',
        description='HTTP port for web_video_server',
    )

    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('rosbridge_port'),
            'address': '127.0.0.1',
        }],
    )

    video_server_node = Node(
        package='web_video_server',
        executable='web_video_server',
        name='web_video_server',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('video_port'),
            'address': '127.0.0.1',
            'server_threads': 2,
            'ros_threads': 2,
            # 默认压缩质量，可在 URL 参数中覆盖
            'default_stream_type': 'mjpeg',
        }],
    )

    webui_state_bridge_node = Node(
        package='hw_insight',
        executable='webui_state_bridge',
        name='webui_state_bridge',
        output='screen',
    )

    system_health_node = Node(
        package='hw_insight',
        executable='system_health_publisher',
        name='system_health_publisher',
        output='screen',
    )

    return LaunchDescription([
        rosbridge_port_arg,
        video_port_arg,
        rosbridge_node,
        video_server_node,
        webui_state_bridge_node,
        system_health_node,
    ])
