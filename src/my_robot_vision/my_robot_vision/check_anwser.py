#!/usr/bin/env python3

import json
import math
import threading
from pathlib import Path

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
import tf2_ros


class CheckAnswer(Node):
    def __init__(self):
        super().__init__("check_anwser")
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer, self
        )

    @staticmethod
    def quaternion_to_rotation_matrix(rotation):
        x = rotation.x
        y = rotation.y
        z = rotation.z
        w = rotation.w

        return np.array(
            [
                [
                    1.0 - 2.0 * (y * y + z * z),
                    2.0 * (x * y - z * w),
                    2.0 * (x * z + y * w),
                ],
                [
                    2.0 * (x * y + z * w),
                    1.0 - 2.0 * (x * x + z * z),
                    2.0 * (y * z - x * w),
                ],
                [
                    2.0 * (x * z - y * w),
                    2.0 * (y * z + x * w),
                    1.0 - 2.0 * (x * x + y * y),
                ],
            ],
            dtype=float,
        )

    @staticmethod
    def rotation_angle_deg(R_a, R_b):
        R_delta = R_a @ R_b.T
        cosine = (np.trace(R_delta) - 1.0) / 2.0
        cosine = float(np.clip(cosine, -1.0, 1.0))
        return math.degrees(math.acos(cosine))

    def lookup_known_transform(self):
        transform = self.tf_buffer.lookup_transform(
            "base_link",
            "camera_link_optical",
            rclpy.time.Time(),
            timeout=Duration(seconds=5.0),
        )

        R_cam2base = self.quaternion_to_rotation_matrix(
            transform.transform.rotation
        )
        t_cam2base = np.array(
            [
                transform.transform.translation.x,
                transform.transform.translation.y,
                transform.transform.translation.z,
            ],
            dtype=float,
        )

        T_cam2base = np.eye(4, dtype=float)
        T_cam2base[:3, :3] = R_cam2base
        T_cam2base[:3, 3] = t_cam2base

        return R_cam2base, t_cam2base, T_cam2base

    @staticmethod
    def load_calibration():
        calibration_path = (
            Path.home()
            / ".ros"
            / "ur5_hand_to_eye_calibration.json"
        )

        if not calibration_path.exists():
            return None, calibration_path

        with calibration_path.open("r", encoding="utf-8") as file:
            data = json.load(file)

        R_calib = np.asarray(data["R_cam2base"], dtype=float)
        t_calib = np.asarray(
            data["t_cam2base"], dtype=float
        ).reshape(3)

        return (R_calib, t_calib, data), calibration_path

    def print_result(self):
        R_known, t_known, T_known = self.lookup_known_transform()

        np.set_printoptions(
            precision=6,
            suppress=True,
            linewidth=120,
        )

        print("\n========== URDF/Gazebo 真值 ==========")
        print("变换方向：base_link <- camera_link_optical")
        print("约定：p_base = R_cam2base @ p_cam + t_cam2base")
        print("\nR_cam2base:")
        print(R_known)
        print("\nt_cam2base [m]:")
        print(t_known)
        print("\nT_cam2base:")
        print(T_known)

        calibration, calibration_path = self.load_calibration()

        if calibration is None:
            print(
                "\n未找到标定结果文件，已跳过比较："
                f"{calibration_path}"
            )
            return

        R_calib, t_calib, data = calibration

        if R_calib.shape != (3, 3) or t_calib.shape != (3,):
            print(
                "\n标定结果尺寸错误，"
                f"R={R_calib.shape}, t={t_calib.shape}"
            )
            return

        translation_error = t_calib - t_known
        translation_norm = float(
            np.linalg.norm(translation_error)
        )
        rotation_error_deg = self.rotation_angle_deg(
            R_calib, R_known
        )

        print("\n========== 手眼标定结果 ==========")
        print(f"标定文件：{calibration_path}")
        print(f"样本数量：{data.get('sample_count', '未知')}")
        print(f"求解方法：{data.get('method', '未知')}")
        print("\nR_cam2base:")
        print(R_calib)
        print("\nt_cam2base [m]:")
        print(t_calib)

        print("\n========== 标定误差 ==========")
        print(
            "平移误差（标定值 - 真值）"
            " [dx, dy, dz, m]:"
        )
        print(translation_error)
        print(f"平移总误差：{translation_norm:.6f} m")
        print(
            f"平移总误差：{translation_norm * 1000.0:.3f} mm"
        )
        print(f"旋转误差：{rotation_error_deg:.6f} deg")


def main(args=None):
    rclpy.init(args=args)
    node = CheckAnswer()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    spin_thread = threading.Thread(
        target=executor.spin,
        daemon=True,
    )
    spin_thread.start()

    try:
        node.print_result()
    except Exception as error:
        node.get_logger().error(
            f"读取或比较变换失败：{error}"
        )
        raise
    finally:
        executor.shutdown()
        spin_thread.join(timeout=1.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
