import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
import yaml

class CalibInfoPublisher(Node):
    def __init__(self):
        super().__init__('calib_info_pub')
        # 发布到 /camera/camera_info（直接覆盖 Gazebo 的，这样最省事）
        self.pub = self.create_publisher(CameraInfo, '/camera/camera_info', 10)
        
        yaml_path = '/home/yu/.ros/camera_info/camera1.yaml'
        
        try:
            with open(yaml_path, 'r') as f:
                calib_data = yaml.safe_load(f)
            
            self.info_msg = CameraInfo()
            self.info_msg.width = calib_data['image_width']
            self.info_msg.height = calib_data['image_height']
            self.info_msg.k = [float(x) for x in calib_data['camera_matrix']['data']]
            self.info_msg.d = [float(x) for x in calib_data['distortion_coefficients']['data']]
            self.info_msg.r = [float(x) for x in calib_data['rectification_matrix']['data']]
            self.info_msg.p = [float(x) for x in calib_data['projection_matrix']['data']]
            self.info_msg.distortion_model = calib_data['distortion_model']
            self.get_logger().info(f'成功加载 YAML: {yaml_path}')
        except Exception as e:
            self.get_logger().error(f'读取 YAML 失败: {e}')
            return

        # 订阅原始图像，当图像来的时候，同步发 camera_info
        self.sub = self.create_subscription(Image, '/camera/image_raw', self.image_cb, 10)

    def image_cb(self, msg):
        # 完美同步：直接把图像的时间戳赋给 camera_info
        self.info_msg.header.stamp = msg.header.stamp
        self.info_msg.header.frame_id = msg.header.frame_id
        self.pub.publish(self.info_msg)

def main():
    rclpy.init()
    node = CalibInfoPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()