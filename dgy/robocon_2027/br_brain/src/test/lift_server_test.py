#!/usr/bin/env python3
import time

import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node

from br_brain.action import Lift


# goal.status 的语义 与 Lift.action 里的常量一致
STATUS_NAME = {
    Lift.Goal.INIT: 'INIT',
    Lift.Goal.LIFT_FRONT: 'LIFT_FRONT',
    Lift.Goal.LIFT_BACK: 'LIFT_BACK',
    Lift.Goal.LIFT_ALL: 'LIFT_ALL',
}


class FakeLiftServer(Node):
    def __init__(self):
        super().__init__('fake_lift_server')
        # 'Lift_action' 必须和客户端一致
        self._server = ActionServer(self, Lift, 'Lift_action', self.execute_callback)

    def execute_callback(self, goal_handle):
        status = goal_handle.request.status
        self.get_logger().info(f'收到 goal status={status} ({STATUS_NAME.get(status, "UNKNOWN")})')

        # Lift.action 没有 feedback 字段 这里用阻塞 sleep 模拟抬腿耗时
        for i in range(1, 4):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info('已取消')
                return Lift.Result()

            self.get_logger().info(f'抬腿中 {i}/3')
            time.sleep(1.0)          # 假服务器用阻塞sleep即可

        result = Lift.Result()
        result.success = True
        result.message = 'success'
        goal_handle.succeed()
        self.get_logger().info('抬腿完成')
        return result


def main():
    rclpy.init()
    node = FakeLiftServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
