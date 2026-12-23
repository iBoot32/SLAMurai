# SLAMurai: Dashing launch syntax (node_executable / node_name).
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rf2o_laser_odometry',
            node_executable='rf2o_laser_odometry_node',
            node_name='rf2o_laser_odometry',
            output='screen',
            parameters=[{
                'laser_scan_topic': '/scan',
                'odom_topic': '/odom_rf2o',
                'publish_tf': False,              # the EKF owns odom -> base_footprint
                'base_frame_id': 'base_footprint',
                'odom_frame_id': 'odom',
                'init_pose_from_topic': '',
                'freq': 20.0}],                   # loop rate >= 2x the A1 scan rate (<= 10 Hz): a scan waits at most 50 ms
        ),
    ])
