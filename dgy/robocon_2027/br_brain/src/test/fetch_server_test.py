#!/usr/bin/env python3
import time

import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node

from br_brain.action import Fetch


class FakeGrabServer(Node):
    def __init__(self):
        super().__init__('fake_grab_server')
        # "grab" 必须和客户端一致
        self._server = ActionServer(self, Fetch, 'Fetch_action', self.execute_callback)

    def execute_callback(self, goal_handle):
        self.get_logger().info(f'收到 goal item={goal_handle.request.item}')

        feedback = Fetch.Feedback()
        running = 1
        for i in range(1, 6):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info('已取消')
                return Fetch.Result()

            feedback.progress = i * 20
            goal_handle.publish_feedback(feedback)
            time.sleep(1.0)          # 假服务器用阻塞sleep即可

        result = Fetch.Result()
        result.message = 'success'
        goal_handle.succeed()
        return result


def main():
    rclpy.init()
    node = FakeGrabServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
