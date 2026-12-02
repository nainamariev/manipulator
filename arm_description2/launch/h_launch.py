from launch import LaunchDescription
from launch_ros.actions import Node
import os

VENV_PATH = os.path.expanduser("/home/naina-si3521/arm_ws/.venv")   # your venv folder
PYTHON_VERSION = "3.10" 
VENV_SITE_PACKAGES = os.path.join(
    VENV_PATH, "lib", f"python{PYTHON_VERSION}", "site-packages"
)


def generate_launch_description():
    pythonpath = VENV_SITE_PACKAGES + os.pathsep + os.environ.get("PYTHONPATH", "")
 

    return LaunchDescription([


        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='camera_node',
            output='screen',
            parameters=[
                {'video_device': '/dev/video0'},
                {'image_size': [640, 480]},
                {'pixel_format': 'YUYV'},
                {'output_encoding': "rgb8"}
            ]
        ),
        # Node(
        #     package='bodypose',
        #     executable='final_pose',
        #     name='final_detect',
        #     output='screen'
        # ),

        Node(
            package='arm_description2',
            executable='h',
            name='hand_detect',
            output='screen',
            additional_env={"PYTHONPATH": pythonpath},

       ),
        Node(
            package='rqt_image_view',
            executable='rqt_image_view',
            name='rqt_image_view',
            output='screen',
           

        )
       
 ])