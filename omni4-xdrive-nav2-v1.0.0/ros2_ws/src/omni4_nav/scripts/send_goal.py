#!/usr/bin/env python3
"""Use Nav2 ComputePathToPose A* and FollowPath with DWB or OmniTEB."""
import argparse
import sys
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav2_msgs.action import ComputePathToPose, FollowPath
from geometry_msgs.msg import PoseStamped
from action_msgs.msg import GoalStatus


def wait_future(node, future, timeout):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise TimeoutError('Nav2 action timed out; inspect lifecycle nodes and TF')
    return future.result()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--x', type=float, default=4.0)
    parser.add_argument('--y', type=float, default=3.4)
    parser.add_argument('--yaw', type=float, default=0.0)
    parser.add_argument('--planner', choices=['dwb','teb'], default='dwb')
    args=parser.parse_args()
    rclpy.init()
    node=Node('omni4_goal_client', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    compute=ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
    follow=ActionClient(node, FollowPath, 'follow_path')
    try:
        if not compute.wait_for_server(timeout_sec=20):
            raise RuntimeError('planner_server not active')
        if not follow.wait_for_server(timeout_sec=20):
            raise RuntimeError('controller_server not active')
        pose=PoseStamped()
        pose.header.frame_id='map'
        pose.header.stamp=node.get_clock().now().to_msg()
        pose.pose.position.x=args.x
        pose.pose.position.y=args.y
        pose.pose.orientation.z=__import__('math').sin(args.yaw/2)
        pose.pose.orientation.w=__import__('math').cos(args.yaw/2)
        goal=ComputePathToPose.Goal()
        goal.goal=pose
        goal.planner_id='GridBased'
        path_handle=wait_future(node,compute.send_goal_async(goal),15)
        if not path_handle or not path_handle.accepted:
            raise RuntimeError('A* path goal rejected')
        path_result=wait_future(node,path_handle.get_result_async(),35)
        if path_result.status!=GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError('A* path failed, status '+str(path_result.status))
        path=path_result.result.path
        if len(path.poses)<2:
            raise RuntimeError('A* returned no usable path')
        node.get_logger().info('A* path has %d poses'%len(path.poses))
        motion=FollowPath.Goal()
        motion.path=path
        motion.controller_id='DWB' if args.planner=='dwb' else 'OmniTEB'
        motion.goal_checker_id='goal_checker'
        handle=wait_future(node,follow.send_goal_async(motion),15)
        if not handle or not handle.accepted:
            raise RuntimeError('FollowPath goal rejected: '+motion.controller_id)
        result=wait_future(node,handle.get_result_async(),250)
        print('FollowPath',motion.controller_id,'status',result.status)
        if result.status!=GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError('FollowPath failed or aborted: status '+str(result.status))
        print('SUCCESS: navigation completed with',motion.controller_id)
    except Exception as exc:
        node.get_logger().error(str(exc))
        sys.exit_code=1
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
