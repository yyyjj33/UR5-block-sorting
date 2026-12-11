import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from message_filters import Subscriber,TimeSynchronizer,ApproximateTimeSynchronizer

import cv2
import numpy as np
from rclpy.duration import Duration
import tf_transformations

import tf2_ros

from ur5_interfaces.msg import Block
from ur5_interfaces.msg import Blocks


class ColorDetector(Node):
    def __init__(self):
        super().__init__("color_detector")
        self.pose_pub = self.create_publisher(Blocks, '/color_coordinates', 10)
        self.image_suber = Subscriber(self,Image,"/camera/image_raw")
        self.depth_image_suber = Subscriber(self,Image,"/camera/depth/image_raw")
        self.sync = ApproximateTimeSynchronizer(
            [self.image_suber,self.depth_image_suber],
            queue_size=5,
            slop=0.05
        )
        self.sync.registerCallback(self.SyncCallback)

        self.bridge = CvBridge()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer,self)

        ##camera_info
        self.fx = 878.634#586.689#585.756
        self.fy = 878.634#586.707#585.756
        self.cx = 480#318.727#320.5
        self.cy = 240#159.003#160.5
        self.depth_arr=None
        self.depth_ecoding_ok =False

    def SyncCallback(self,rgb_msg,depth_msg):
        if depth_msg.encoding != "32FC1":
                    self.get_logger().error("不是 32FC1！")
                    self.depth_ecoding_ok =False
                    return
        self.depth_ecoding_ok =True
        arr = np.frombuffer(depth_msg.data,dtype=np.float32).reshape(depth_msg.height,depth_msg.width)
        self.depth_arr = arr

        if self.depth_arr is None or not self.depth_ecoding_ok:
            self.get_logger().warn("还没有收到有效深度图，跳过")
            return 

        ### convert ros img(RGB) to opencv (BGR) 
        try:
            frame = self.bridge.imgmsg_to_cv2(rgb_msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"failed to convert img:{e}")
            return

        ###convert to hsv
        hsv = cv2.cvtColor(frame,cv2.COLOR_BGR2HSV)

        #defind color range(HSV)
        color_ranges={
            "R":[(0,250,250),(10,255,255)],
            "G":[(55,255,255),(60,255,255)],
            "B":[(90,255,255),(128,255,255)]
        }

        for_info = []
        block_temp = []
        for color_id,(lower,upper) in color_ranges.items():
            lower = np.array(lower)
            upper = np.array(upper)
            mask = cv2.inRange(hsv,lower,upper)

            mask = cv2.erode(mask, None, iterations=2)
            mask = cv2.dilate(mask, None,iterations=2)

            contours,_ = cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    
            for cnt in contours:
                if cv2.contourArea(cnt)>1:
                    x,y,w,h = cv2.boundingRect(cnt)
                    cx_pix,cy_pix = x+w//2 ,y+h//2
                    ##cx_pix=u  ,  cy_pix=v

                    ###draw box,label
                    cv2.rectangle(frame, (x,y), (x+w,y+h),(0,0,0),1)
                    cv2.putText(frame,color_id,(x,y-10),
                                cv2.FONT_HERSHEY_SIMPLEX,0.6, (0,0,0),1)

                    ###convert pixel -> camera frame
                    d = self.depth_arr[cy_pix,cx_pix]
                    if d <= 0.0 or np.isnan(d):
                        self.get_logger().warn(f"u={cx_pix},v={cy_pix} 深度无效，跳过")
                        continue
                    W = w*(d/self.fx)

                    Z = d + W/2
                    X = (cx_pix-self.cx)*d/self.fx
                    Y = (cy_pix-self.cy)*d/self.fy
                    

                    try:
                        t = self.tf_buffer.lookup_transform(
                            "base_link",
                            "camera_link_optical",
                            rclpy.time.Time(),
                            timeout = Duration(seconds=1.0))

                        trans = np.array([
                            t.transform.translation.x,
                            t.transform.translation.y,
                            t.transform.translation.z
                        ])
                        
                        rot = [
                            t.transform.rotation.x,
                            t.transform.rotation.y,
                            t.transform.rotation.z,
                            t.transform.rotation.w
                        ]
                        
                        # Create 4x4 transformation matrix
                        T = tf_transformations.quaternion_matrix(rot)
                        T[:3, 3] = trans

                        # Transform point from camera frame to base frame
                        pt_cam = np.array([X, Y, Z, 1.0])
                        pt_base = T @ pt_cam

                        # Adjust X coordinate for blue and green(because fallen down influence)
                        #if color_id == "B":
                            #pt_base[1] -= 0.0065
                        #elif color_id == "G":
                            #pt_base[1] += 0.005

                        # Publish color ID + coordinates in panda_link0 frame  +++width
                        msg_str = f"{color_id},{pt_base[0]:.3f},{pt_base[1]:.3f},{pt_base[2]:.3f},{W:.3f}"
                        for_info.append(msg_str)

                        blk = Block()
                        blk.color = color_id
                        blk.x = pt_base[0]
                        blk.y = pt_base[1]
                        blk.z = pt_base[2]
                        blk.w = W
                        block_temp.append(blk)
                       
                        #self.pose_pub.publish(String(data=msg_str))
                        #self.get_logger().info(msg_str)
                        
                    except (tf2_ros.LookupException, 
                            tf2_ros.ConnectivityException, 
                            tf2_ros.ExtrapolationException) as e:
                        self.get_logger().warn(f"TF lookup failed: {e}")
                    except Exception as e:
                        self.get_logger().error(f"Unexpected error in TF transform: {e}")


        #msg_list.blocks = toCblocks_list
        msg_list = Blocks()
        msg_list.blocks = block_temp
        self.pose_pub.publish(msg_list)
        self.get_logger().info(f"发布色块数组：{for_info}")

        # Show image in window
        try:
            cv2.namedWindow("Color Detection", cv2.WINDOW_NORMAL)
            cv2.resizeWindow("Color Detection", 640, 320)
            cv2.imshow("Color Detection", frame)
            cv2.waitKey(1)
        except Exception as e:
            self.get_logger().warn(f"OpenCV display error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = ColorDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()
