import sys

from tutorial_interfaces.srv import AddTwoInts

import rclpy
from rclpy.node import Node


class AddTwoIntsClient(Node):

    def __init__(self):
        super().__init__('add_two_ints_client')
        self.cli = self.create_client(AddTwoInts, 'add_two_ints')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('等待服务端 add_two_ints 上线...')

    def send_request(self, a, b):
        req = AddTwoInts.Request()
        req.a = a
        req.b = b
        return self.cli.call_async(req)


def main(args=None):
    rclpy.init(args=args)

    if len(sys.argv) != 3:
        print('用法: ros2 run py_srvcli client <整数a> <整数b>')
        rclpy.shutdown()
        return

    try:
        a = int(sys.argv[1])
        b = int(sys.argv[2])
    except ValueError:
        print('错误: 两个参数都必须是整数，例如: ros2 run py_srvcli client 3 5')
        rclpy.shutdown()
        return

    node = AddTwoIntsClient()
    future = node.send_request(a, b)
    rclpy.spin_until_future_complete(node, future)

    try:
        response = future.result()
        node.get_logger().info(f'计算结果: {a} + {b} = {response.sum}')
    except Exception as e:
        node.get_logger().error(f'服务调用失败: {e}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()