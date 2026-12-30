"""MoveIt for the arm: move_group, planning with OMPL and executing through arm_cont.

Start the robot first (view_gazebo.launch.py for the sim, real_robot.launch.py for the
rover); they run the arm controller and publish /joint_states. Then:

    ros2 launch tros_sldworks_pkg moveit.launch.py                     # sim
    ros2 launch tros_sldworks_pkg moveit.launch.py use_sim_time:=false use_sim:=false
    ros2 launch tros_sldworks_pkg moveit.launch.py rviz:=true          # with the MoveIt RViz panel

nav2.launch.py starts this too (use_moveit:=true, the default), so the autonomy
mission can stow the arm.

The named arm poses (stowed, ready) are group states in config/moveit/tros_rover.srdf.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def nodes(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    use_sim = LaunchConfiguration('use_sim').perform(context)
    config = (
        MoveItConfigsBuilder('tros_rover', package_name='tros_sldworks_pkg')
        .robot_description(file_path='urdf/robot_description.urdf.xacro',
                           mappings={'use_sim': use_sim})
        .robot_description_semantic(file_path='config/moveit/tros_rover.srdf')
        .robot_description_kinematics(file_path='config/moveit/kinematics.yaml')
        .joint_limits(file_path='config/moveit/joint_limits.yaml')
        .trajectory_execution(file_path='config/moveit/moveit_controllers.yaml')
        .planning_scene_monitor(publish_robot_description=False,
                                publish_robot_description_semantic=True)
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .to_moveit_configs()
    )
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[config.to_dict(), {'use_sim_time': use_sim_time}],
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_moveit',
        output='log',
        parameters=[config.robot_description, config.robot_description_semantic,
                    config.robot_description_kinematics, config.planning_pipelines,
                    config.joint_limits, {'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    return [move_group, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_sim', default_value='true',
                              description='Robot description for the sim (true) or the real rover (false)'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Also open RViz (add the MotionPlanning display)'),
        OpaqueFunction(function=nodes),
    ])
