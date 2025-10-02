import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        pkg_dir = os.path.join(os.getenv('HOME'), 'quad_ws', 'src', 'quang_pkg', 'quang_pkg')  # thay đổi nếu bạn dùng tên khác
        script_path = os.path.join(pkg_dir, 'start_micro_ros_agent.sh')
        # Node ROS 2
        Node(
            package='quang_pkg',
            executable='position_hold',
            name='position_hold',
            output='screen'
        ),

        # Lệnh terminal chạy song song
        ExecuteProcess(
            cmd=[
                'libcamera-vid',
                '-n',
                '-t', '0',
                '--width', '1640',
                '--height', '1232',
                '--framerate', '30',
                '--codec', 'mjpeg',
                '-o', 'udp://127.0.0.1:5000'
            ],
            output='screen'
        ),

        ExecuteProcess(
            cmd=['bash', script_path],
            cwd=pkg_dir,
            output='screen'
        )

    ])
