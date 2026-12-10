import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import numpy as np

class DepthCheck(Node):
    def __init__(self):
        super().__init__("depth_check")
        self.sub = self.create_subscription(
            Image,
            "/camera/depth/image_raw",
            self.cb,
            10
        )
    def cb(self, msg):
        if msg.encoding != "32FC1":
            self.get_logger().error("不是 32FC1！")
            return
        arr = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
        # 取画面中心像素
        u = msg.width // 2
        v = msg.height // 2
        d = arr[v, u]
        self.get_logger().info(f"中心 u={u},v={v}, depth={d:.3f} m")
        # 打印完就退出，不想一直跑可以加 rclpy.shutdown()

def main():
    rclpy.init()
    rclpy.spin(DepthCheck())
    rclpy.shutdown()

if __name__ == "__main__":
    main()
