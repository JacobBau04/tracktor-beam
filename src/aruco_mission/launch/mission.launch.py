"""
Launch file for the ArUco tag-to-tag mission.

Starts:
  1. Camera image bridge (Gazebo -> ROS 2)
  2. Camera info bridge (Gazebo -> ROS 2)
  3. ArUco tracker (detects tag 3, publishes /target_pose)
  4. Mission node (state machine: takeoff -> search -> approach -> land)

Prerequisites (run in separate terminals):
  Terminal 1: cd ~/PX4-Autopilot && PX4_GZ_WORLD=aruco make px4_sitl gz_x500_mono_cam_down
  Terminal 2: snap run micro-xrce-dds-agent udp4 -p 8888
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    return LaunchDescription([
        # Bridge camera image from Gazebo to ROS 2
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='image_bridge',
            arguments=[
                '/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/imager/image@sensor_msgs/msg/Image@gz.msgs.Image'
            ],
            output='screen',
        ),
        # Bridge camera info from Gazebo to ROS 2
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='camera_info_bridge',
            arguments=[
                '/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/imager/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo'
            ],
            output='screen',
        ),
        # ArUco tracker: detects tag 3 and publishes /target_pose
        Node(
            package='aruco_tracker',
            executable='aruco_tracker',
            name='aruco_tracker',
            output='screen',
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('aruco_tracker'), 'cfg', 'params.yaml'
                ])
            ]
        ),
        # Mission node: state machine controlling the drone
        Node(
            package='aruco_mission',
            executable='mission_node',
            name='aruco_mission',
            output='screen',
        ),
    ])
