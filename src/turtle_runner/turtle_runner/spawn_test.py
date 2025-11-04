# test_spawn.py
import rclpy
from rclpy.node import Node
from turtlesim.srv import Spawn

class TestSpawn(Node):
    def __init__(self):
        super().__init__('test_spawn')
        self.cli = self.create_client(Spawn, '/spawn')
        if not self.cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('/spawn not available.')
            rclpy.shutdown()
            return
        req = Spawn.Request()
        req.x = 3.0; req.y = 3.0; req.theta = 0.0; req.name = 'path_turtle'
        future = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result():
            self.get_logger().info(f"Spawned: {future.result().name}")
        else:
            self.get_logger().error("Spawn failed.")
        rclpy.shutdown()

def main():
    rclpy.init()
    TestSpawn()

if __name__ == '__main__':
    main()
