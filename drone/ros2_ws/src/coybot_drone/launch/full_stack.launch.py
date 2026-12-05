#!/usr/bin/env python3
"""
Full Stack Launch File - Launches all components for autonomous drone navigation.

Components:
- Camera bridge (RGB-D to ROS2)
- MAVLink bridge (Nav2 commands to flight controller)
- Isaac ROS Visual SLAM, fed by the D435i's two IR imagers + IMU through
  realsense2_camera (emitter off)
- Nav2 navigation stack

cuVSLAM needs a real stereo PAIR: the D435i's left and right IR imagers
(infra1 / infra2, 50 mm baseline, same exposure). RGB + depth is not a stereo
pair (depth is computed from the IR pair, and RGB is a different sensor), which
is what this file used to feed it. The IR stereo module can only be opened by
one process, so with SLAM on the coybot camera bridge publishes RGB only.
The non-ROS path (vio_cuvslam.py sidecar + vio_bridge) does the same with
pyrealsense2; run one or the other, not both.
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Package directories
    pkg_share = get_package_share_directory('coybot_drone')
    
    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    enable_slam = LaunchConfiguration('enable_slam', default='true')
    enable_nav2 = LaunchConfiguration('enable_nav2', default='true')
    
    # Declare arguments
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )
    
    declare_enable_slam = DeclareLaunchArgument(
        'enable_slam',
        default_value='true',
        description='Enable Isaac ROS Visual SLAM'
    )
    
    declare_enable_nav2 = DeclareLaunchArgument(
        'enable_nav2',
        default_value='true',
        description='Enable Nav2 navigation stack'
    )
    
    # Camera bridge node
    camera_node = Node(
        package='coybot_drone',
        executable='camera_node',
        name='camera_bridge',
        parameters=[{
            'use_sim_time': use_sim_time,
            'fps': 30,
            # the stereo module (depth + IR) belongs to realsense2_camera when SLAM runs
            'enable_depth': PythonExpression(["'", enable_slam, "' != 'true'"]),
            'rgb_width': 1280,
            'rgb_height': 720,
        }],
        output='screen'
    )
    
    # MAVLink bridge node
    mavlink_node = Node(
        package='coybot_drone',
        executable='mavlink_bridge',
        name='mavlink_bridge',
        parameters=[{
            'use_sim_time': use_sim_time,
            'serial_port': '/dev/ttyACM0',
            'baud_rate': 115200,
            'state_publish_rate': 10.0,
        }],
        output='screen'
    )
    
    # D435i IR pair + IMU for cuVSLAM (realsense2_camera 4.x). Emitter OFF: the
    # projector's dot pattern moves with the camera and would be tracked as
    # features. Colour and depth stay off here (see the camera bridge above).
    realsense_ir_node = GroupAction(
        condition=IfCondition(enable_slam),
        actions=[
            Node(
                package='realsense2_camera',
                executable='realsense2_camera_node',
                name='camera',
                namespace='',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'enable_color': False,
                    'enable_depth': False,
                    'enable_infra1': True,
                    'enable_infra2': True,
                    'depth_module.infra_profile': '848x480x30',
                    'depth_module.emitter_enabled': 0,
                    'enable_gyro': True,
                    'enable_accel': True,
                    'gyro_fps': 200,
                    'accel_fps': 250,
                    'unite_imu_method': 2,          # linear interpolation onto the gyro times
                    'enable_sync': True,
                }],
                output='screen'
            )
        ]
    )

    # Isaac ROS Visual SLAM (cuVSLAM) on the IR pair, stereo-inertial.
    # Note: This requires Isaac ROS to be installed
    vslam_node = GroupAction(
        condition=IfCondition(enable_slam),
        actions=[
            Node(
                package='isaac_ros_visual_slam',
                executable='visual_slam_node',
                name='visual_slam',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'denoise_input_images': False,
                    'rectified_images': True,        # D4xx IR streams are rectified on the camera
                    'enable_imu_fusion': True,
                    'enable_slam_visualization': True,
                    'enable_landmarks_view': True,
                    'enable_observations_view': True,
                    'map_frame': 'map',
                    'odom_frame': 'odom',
                    'base_frame': 'base_link',
                    'imu_frame': 'camera_gyro_optical_frame',
                    'camera_optical_frames': ['camera_infra1_optical_frame',
                                              'camera_infra2_optical_frame'],
                    # Isaac ROS 2.x name for the same thing
                    'input_left_camera_frame': 'camera_infra1_optical_frame',
                    'input_right_camera_frame': 'camera_infra2_optical_frame',
                }],
                remappings=[
                    ('visual_slam/image_0', '/camera/infra1/image_rect_raw'),
                    ('visual_slam/camera_info_0', '/camera/infra1/camera_info'),
                    ('visual_slam/image_1', '/camera/infra2/image_rect_raw'),
                    ('visual_slam/camera_info_1', '/camera/infra2/camera_info'),
                    ('visual_slam/imu', '/camera/imu'),
                ],
                output='screen'
            )
        ]
    )

    # Nav2 navigation stack
    nav2_params_file = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    
    nav2_launch = GroupAction(
        condition=IfCondition(enable_nav2),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([
                        FindPackageShare('nav2_bringup'),
                        'launch',
                        'navigation_launch.py'
                    ])
                ]),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'params_file': nav2_params_file,
                    'use_composition': 'True',
                    'autostart': 'true',
                }.items()
            )
        ]
    )
    
    # Static TF publisher for camera frames
    # These should ideally come from URDF, but this works for now.
    # The D435i looks straight DOWN: its camera_link (x out of the lens) is the
    # body's x pitched +90 deg about y. realsense2_camera publishes
    # camera_link -> camera_infra1/2_optical_frame and camera_gyro_optical_frame.
    static_tf_camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_tf',
        arguments=[
            '0', '0', '-0.1',            # x, y, z offset from base_link (below it)
            '0', '1.5707963', '0',       # yaw, pitch, roll
            'base_link',
            'camera_link'
        ]
    )

    return LaunchDescription([
        # Arguments
        declare_use_sim_time,
        declare_enable_slam,
        declare_enable_nav2,
        
        # Nodes
        camera_node,
        mavlink_node,
        static_tf_camera,
        
        # Optional components
        realsense_ir_node,
        vslam_node,
        nav2_launch,
    ])
