import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image,CameraInfo
from geometry_msgs.msg import TransformStamped
import tf2_ros
import cv2
import numpy as np
from cv_bridge import CvBridge
from cv2 import calibrateHandEye

import json
from datetime import datetime, timezone
from pathlib import Path

class HandToEye(Node):
    def __init__(self):
        super().__init__("hand_to_eye")
        self.R_gripper2base = []
        self.t_gripper2base = []
        self.R_target2cam = []
        self.t_target2cam = []

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer,self)

        self.K =None
        self.D =None
        self.chessboard_size = (7,6)
        self.square_size = 0.02

        self.cv_img = None
        self.bridge = CvBridge()
        self.got_camera_info = False
        self.get_logger().info("====Eye-to-Hand 采集器启动 ====")
        self.get_logger().info("回车采集一组；输入 solve 开始求解；输入 quit 退出")
        self.image_sub = self.create_subscription(Image,"/camera/image_raw",self.imagesubCallback,10)
        self.caminfo_sub = self.create_subscription(CameraInfo,"/camera/camera_info",self.caminfoSubCallback,10)
        import threading
        threading.Thread(target=self.input_thread, daemon=True).start()

    def save_calibration(self, R_cam2base, t_cam2base, method_name="TSAI"):
        """保存眼在手外标定结果，变换方向：p_base = R @ p_cam + t。"""
        R = np.asarray(R_cam2base, dtype=float)
        t = np.asarray(t_cam2base, dtype=float).reshape(3, 1)

        if R.shape != (3, 3) or t.shape != (3, 1):
            self.get_logger().error(
                f"标定结果尺寸错误：R={R.shape}, t={t.shape}"
            )
            return

        if not np.all(np.isfinite(R)) or not np.all(np.isfinite(t)):
            self.get_logger().error("标定结果包含 NaN 或 Inf，拒绝保存")
            return

        T_cam2base = np.eye(4, dtype=float)
        T_cam2base[:3, :3] = R
        T_cam2base[:3, 3] = t[:, 0]

        output_path = (
            Path.home() / ".ros" / "ur5_hand_to_eye_calibration.json"
        )
        output_path.parent.mkdir(parents=True, exist_ok=True)

        data = {
            "created_at": datetime.now(timezone.utc).isoformat(),
            "method": method_name,
            "sample_count": len(self.R_gripper2base),
            "parent_frame": "base_link",
            "camera_frame": "camera_link_optical",
            "transform_name": "T_cam2base",
            "convention": "p_base = R_cam2base @ p_cam + t_cam2base",
            "R_cam2base": R.tolist(),
            "t_cam2base": t.reshape(3).tolist(),
            "T_cam2base": T_cam2base.tolist(),
            "camera_matrix_K": (
                self.K.tolist()
                if getattr(self, "K", None) is not None
                else None
            ),
            "distortion_D": (
                self.D.tolist()
                if getattr(self, "D", None) is not None
                else None
            ),
        }

        # 先写临时文件，再原子替换，避免中途关闭导致文件损坏
        temp_path = output_path.with_suffix(".json.tmp")

        try:
            temp_path.write_text(
                json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False),
                encoding="utf-8"
            )
            temp_path.replace(output_path)
            self.get_logger().info(f"标定结果已保存：{output_path}")
        except Exception as e:
            self.get_logger().error(f"保存标定结果失败：{e}")
    
            
    def caminfoSubCallback(self,msg:CameraInfo):
        if self.got_camera_info:
            return
        self.K = np.array(msg.k).reshape(3, 3)
        self.D = np.array(msg.d)
        self.got_camera_info = True
        self.get_logger().info("已加载相机内参")

    def imagesubCallback(self,msg:Image):
        try:
            self.cv_img = self.bridge.imgmsg_to_cv2(msg,desired_encoding="rgb8")
        except Exception as e:
            self.get_logger().error(f"图像转换失败：{e}")

    def lookup_base_to_end(self):
        try:
            t:TransformStamped = self.tf_buffer.lookup_transform(
                "tool_link",
                "base_link",
                rclpy.time.Time()
            )
        except Exception as e:
            self.get_logger().error(f"查询失败：{e}")
            return None,None
        t_base2tool = np.array([
            t.transform.translation.x,
            t.transform.translation.y,
            t.transform.translation.z,
        ]).reshape(3,1)
        q = t.transform.rotation
        from scipy.spatial.transform import Rotation
        R_base2tool = Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
        return R_base2tool,t_base2tool

    def detect_board_pnp(self):
        if self.cv_img is None or self.K is None: 
            return None,None
        gray = cv2.cvtColor(self.cv_img,cv2.COLOR_RGB2GRAY)
        ret,corners = cv2.findChessboardCorners(gray,self.chessboard_size,None)
        if not ret:
            self.get_logger().warn("未检测到棋盘格")
            return None, None
        # 亚像素
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)

        # 构造棋盘格世界点
        objp = np.zeros((self.chessboard_size[0] * self.chessboard_size[1], 3), np.float32)
        objp[:, :2] = np.mgrid[0:self.chessboard_size[0], 0:self.chessboard_size[1]].T.reshape(-1, 2)
        objp *= self.square_size

        # solvePnP：输出 cam -> board
        ret, rvec, tvec = cv2.solvePnP(objp, corners, self.K, self.D)
        if not ret:
            self.get_logger().warn("solvePnP 失败")
            return None, None
        R_target2cam, _ = cv2.Rodrigues(rvec)
        t_target2cam = tvec.reshape(3, 1)
        return R_target2cam, t_target2cam

    def capture_one(self):
        rg2b,tg2b = self.lookup_base_to_end()
        rt2c,tt2c = self.detect_board_pnp()
        if rg2b is None or rt2c is None:
            self.get_logger().error("采集失败，跳过")
            return
        self.R_gripper2base.append(rg2b)
        self.t_gripper2base.append(tg2b)
        self.R_target2cam.append(rt2c)
        self.t_target2cam.append(tt2c)
        self.get_logger().info(f"采集成功，当前组数：{len(self.R_gripper2base)}")

    def solve(self):
        n = len(self.R_gripper2base)
        if n < 10:
            self.get_logger().error(f"样本太少，当前 {n} 组，建议 >=15")
            return
        R_cam2base, t_cam2base = calibrateHandEye(
            self.R_gripper2base,
            self.t_gripper2base,
            self.R_target2cam,
            self.t_target2cam,
            method=cv2.CALIB_HAND_EYE_TSAI
        )
        self.get_logger().info("==== 标定结果 cam -> base ====")
        self.get_logger().info(f"R:\n{R_cam2base}")
        self.get_logger().info(f"t:\n{t_cam2base}")

        self.save_calibration(
            R_cam2base,
            t_cam2base,
            method_name="CALIB_HAND_EYE_TSAI"
        )

    def input_thread(self):
        while True:
            cmd = input("> ")
            if cmd == "quit":
                rclpy.shutdown()
                break
            elif cmd == "solve":
                self.solve()
            else:
                self.capture_one()

def main(args = None):
    rclpy.init()
    node = HandToEye()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    