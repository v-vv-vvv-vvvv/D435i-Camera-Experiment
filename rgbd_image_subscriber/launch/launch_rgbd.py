import launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch_ros.actions import Node  # 从 launch_ros.actions 导入 Node
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_namespace',
            default_value='',
            description='Namespace for the Realsense Camera'
        ),
        DeclareLaunchArgument(
            'rgbd_image_topic',
            default_value='/camera/color/image_raw',
            description='Topic for RGBD image'
        ),
        
        # 启动 realsense2_camera 包的 launch 文件
        LogInfo(
            condition=None,
            msg="Launching Realsense2 Camera node with ROS 2 launch"
        ),
        
        # 直接使用 ros2 命令来启动 rs_launch.py
        Node(
            package='realsense2_camera',
            executable='ros2',
            name='realsense2_camera_launch',
            output='screen',
            arguments=['launch', 'realsense2_camera/launch/rs_launch.py'],  # 启动参数
            parameters=[{'camera_namespace': LaunchConfiguration('camera_namespace')}]
        ),
        
        # 启动 RGBD 图像订阅节点
        Node(
            package='rgbd_image_subscriber',
            executable='image_listener',
            name='rgbd_image_subscriber',
            output='screen',
            parameters=[{'camera_namespace': LaunchConfiguration('camera_namespace')}]
        ),
    ])
