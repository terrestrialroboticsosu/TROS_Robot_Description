"""Real-robot ros2_control bringup (counterpart of view_gazebo.launch.py's controller part).

Drive wheels run on MKS XDrives (ODrive fw 0.5.1) + NEO + 25:1 gearbox through
odrive_hardware_interface; wheels without a serial number, the rotatable joints and the arm
run on mock_components until they have hardware.

Examples (one wheel on hardware):
  USB:  ros2 launch tros_sldworks_pkg real_robot.launch.py front_left_serial:=327634853435
  CAN:  ros2 launch tros_sldworks_pkg real_robot.launch.py wheel_transport:=can front_left_node_id:=0

Drive it like the sim: publish geometry_msgs/TwistStamped on /diff_cont/cmd_vel (same as
nav2 in sim) -- diff_cont stops the wheels if commands stop for cmd_vel_timeout (0.5 s).
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']
WHEEL_ARGS = [f'{w}_serial' for w in WHEELS] + [f'{w}_node_id' for w in WHEELS]
OTHER_ARGS = {
    'wheel_transport': 'usb',
    'can_interface': 'can0',
    'wheel_torque_constant': '0.01748',
    'wheel_gear_ratio': '25.0',
    'left_wheel_direction': '1',
    'right_wheel_direction': '1',
    'wheel_watchdog_timeout': '0.1',
}


def nodes(context):
    pkg_share = get_package_share_directory('tros_sldworks_pkg')
    mappings = {'use_sim': 'false'}
    for name in WHEEL_ARGS + list(OTHER_ARGS):
        mappings[name] = LaunchConfiguration(name).perform(context)
    robot_description = xacro.process_file(
        os.path.join(pkg_share, 'urdf', 'robot_description.urdf.xacro'), mappings=mappings).toxml()
    controllers = os.path.join(pkg_share, 'config', 'real_controllers.yaml')

    transport = mappings['wheel_transport']
    if transport not in ('usb', 'can'):
        raise RuntimeError(f"wheel_transport must be 'usb' or 'can', got '{transport}'")
    key = '_node_id' if transport == 'can' else '_serial'
    on_hw = [f'{w} ({mappings[w + key]})' for w in WHEELS if mappings[w + key]]
    where = f'CAN {mappings["can_interface"]}' if transport == 'can' else 'USB'
    print(f'[real_robot] wheels on XDrive hardware via {where}: {on_hw or "none (all mock)"}; '
          f'gear ratio {mappings["wheel_gear_ratio"]}, directions L {mappings["left_wheel_direction"]} '
          f'R {mappings["right_wheel_direction"]}')

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            output='both',
            parameters=[controllers],
            # Jazzy: the controller manager reads the robot description from this topic
            remappings=[('~/robot_description', '/robot_description')],
        ),
        Node(package='controller_manager', executable='spawner', arguments=['joint_broad'], output='screen'),
        Node(package='controller_manager', executable='spawner', arguments=['diff_cont'], output='screen'),
        Node(package='controller_manager', executable='spawner', arguments=['arm_cont'], output='screen',
             condition=IfCondition(LaunchConfiguration('spawn_arm'))),
    ]


def generate_launch_description():
    args = [DeclareLaunchArgument(f'{w}_serial', default_value='',
                                  description='USB: XDrive serial number (hex); empty = mock wheel') for w in WHEELS]
    args += [DeclareLaunchArgument(f'{w}_node_id', default_value='',
                                   description='CAN: XDrive axis0 can_node_id; empty = mock wheel') for w in WHEELS]
    args += [DeclareLaunchArgument(n, default_value=v) for n, v in OTHER_ARGS.items()]
    args.append(DeclareLaunchArgument('spawn_arm', default_value='true',
                                      description='Spawn arm_cont (arm joints are mock for now)'))
    return LaunchDescription(args + [OpaqueFunction(function=nodes)])
