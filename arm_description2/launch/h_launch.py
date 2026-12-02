from launch import LaunchDescription
from launch_ros.actions import Node
import os
import sys


def generate_launch_description():
    pythonpath_entries = [os.environ.get("PYTHONPATH", "")]
    venv_path = os.environ.get("ARM_DESCRIPTION2_VENV")
    if venv_path:
        python_version = f"{sys.version_info.major}.{sys.version_info.minor}"
        pythonpath_entries.insert(
            0,
            os.path.join(
                venv_path, "lib", f"python{python_version}", "site-packages"
            ),
        )
    pythonpath = os.pathsep.join(entry for entry in pythonpath_entries if entry)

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