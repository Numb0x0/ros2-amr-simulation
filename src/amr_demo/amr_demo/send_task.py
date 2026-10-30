#!/usr/bin/env python3
"""Send a natural-language task to the mission executive and stream its progress.

    ros2 run amr_demo send_task "Pick the red box from Room A and place it on the table in Room E"
"""
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from amr_interfaces.action import ExecuteTask

DEFAULT = 'Pick the red box from Room A and place it on the table in Room E'


def main():
    rclpy.init()
    node = Node('send_task')
    text = ' '.join(remove_ros_args(sys.argv)[1:]).strip() or DEFAULT
    client = ActionClient(node, ExecuteTask, 'execute_task')
    print(f'Command: "{text}"', flush=True)
    if not client.wait_for_server(timeout_sec=30.0):
        print('mission executive (/execute_task) not available')
        return
    fut = client.send_goal_async(
        ExecuteTask.Goal(command=text),
        feedback_callback=lambda fb: print(f'  [{fb.feedback.state}] {fb.feedback.detail}',
                                           flush=True))
    rclpy.spin_until_future_complete(node, fut)
    handle = fut.result()
    if not handle.accepted:
        print('REJECTED (executive busy?)')
        return
    res_fut = handle.get_result_async()
    rclpy.spin_until_future_complete(node, res_fut)
    res = res_fut.result().result
    print(('SUCCESS' if res.success else 'FAILED') + f': {res.message}', flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
