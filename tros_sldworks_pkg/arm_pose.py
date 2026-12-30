"""Move the arm to a named pose through MoveIt.

The named poses (stowed, ready, ...) are the group_state entries in
config/moveit/tros_rover.srdf. MoveIt (move_group, from moveit.launch.py) plans a
collision-free path there and runs it on the arm controller.

    ros2 run tros_sldworks_pkg arm_pose stowed
    ros2 run tros_sldworks_pkg arm_pose ready --ros-args -p use_sim_time:=true

gps_mission uses move_to_named_pose() to stow the arm before driving.
"""
import os
import sys
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.node import Node

GROUP = 'arm'


def srdf_path():
    return os.path.join(get_package_share_directory('tros_sldworks_pkg'),
                        'config', 'moveit', 'tros_rover.srdf')


def named_poses(group=GROUP):
    """{pose name: {joint name: angle}} from the SRDF's group states."""
    poses = {}
    for state in ET.parse(srdf_path()).getroot().findall('group_state'):
        if state.get('group') == group:
            poses[state.get('name')] = {j.get('name'): float(j.get('value'))
                                        for j in state.findall('joint')}
    return poses


def move_to_named_pose(node, name, timeout_s=60.0, velocity_scaling=0.3, tolerance=0.01):
    """Plan and execute a move to a named pose with MoveIt. Returns (ok, message).

    Blocks while it spins `node`, so call it from the node's own thread (as
    gps_mission does), not from inside a callback.
    """
    poses = named_poses()
    if name not in poses:
        return False, f'no pose "{name}" in {srdf_path()} (have: {", ".join(poses)})'

    client = ActionClient(node, MoveGroup, '/move_action')
    try:
        if not client.wait_for_server(timeout_sec=min(timeout_s, 15.0)):
            return False, 'MoveIt (move_group) is not running: start moveit.launch.py'

        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = GROUP
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = velocity_scaling
        req.max_acceleration_scaling_factor = velocity_scaling
        req.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=joint, position=angle, tolerance_above=tolerance,
                            tolerance_below=tolerance, weight=1.0)
            for joint, angle in poses[name].items()])]
        goal.planning_options.plan_only = False

        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
        handle = sent.result()
        if handle is None or not handle.accepted:
            return False, 'MoveIt did not accept the goal'

        done = handle.get_result_async()
        rclpy.spin_until_future_complete(node, done, timeout_sec=timeout_s)
        if not done.done():
            handle.cancel_goal_async()
            return False, f'the move did not finish within {timeout_s:.0f} s; cancelled'
        code = done.result().result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            names = {v: k for k, v in vars(MoveItErrorCodes).items() if isinstance(v, int)}
            return False, f'MoveIt failed: {names.get(code, code)}'
        return True, f'arm at "{name}"'
    finally:
        client.destroy()


def main():
    rclpy.init(args=sys.argv)
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    node = Node('arm_pose')
    try:
        if len(args) != 1:
            print(f'usage: arm_pose <pose>   poses: {", ".join(named_poses())}')
            sys.exit(2)
        ok, message = move_to_named_pose(node, args[0])
        (node.get_logger().info if ok else node.get_logger().error)(message)
        sys.exit(0 if ok else 1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
