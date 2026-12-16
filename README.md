# UR5 机械臂视觉分拣抓取系统

基于 ROS 2、Gazebo、MoveIt 2 和 OpenCV 的 UR5 六轴机械臂仿真分拣项目。

![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Classic_11-FF6600)
![MoveIt](https://img.shields.io/badge/MoveIt-2-0066CC)
![OpenCV](https://img.shields.io/badge/OpenCV-Computer_Vision-5C3EE8?logo=opencv&logoColor=white)

## 项目简介

本项目在 Gazebo 中搭建 UR5 六轴机械臂、二指夹爪、RGB-D 相机和色块分拣场景，完成从视觉感知、目标定位、运动规划到抓取放置的完整闭环。

系统采用固定外置相机，构成 eye-to-hand 视觉结构。视觉节点基于 OpenCV 识别红、绿、蓝三类色块，并结合手眼标定矩阵将目标位置转换到机械臂基坐标系；任务节点通过 MoveIt 2 规划机械臂轨迹，由 `ros2_control` 驱动机械臂与夹爪完成分拣。

## 项目亮点

- **完整分拣闭环**：打通 RGB-D 图像采集、颜色识别、手眼坐标转换、运动规划、夹爪控制和放置流程。
- **eye-to-hand 手眼标定**：使用 7×6 棋盘格、`solvePnP` 和 Tsai 算法标定相机到机械臂基坐标系的变换。
- **视觉与深度结合**：同步 RGB 与深度图像，利用相机内参和深度信息估计色块中心及宽度。
- **MoveIt 2 与 ros2_control 集成**：支持关节空间规划、笛卡尔位姿规划和笛卡尔直线路径。
- **抓取状态管理**：通过状态标志避免任务执行期间重复下发目标，并使用抓取插件改善仿真抓取稳定性。
- **便于调试**：提供控制器测试、深度图检查、手眼标定和标定误差对比工具。

## 量化结果

以下结果均来自当前 Gazebo 仿真环境：

| 指标 | 结果 |
| --- | ---: |
| 支持色块类别 | 红、绿、蓝 3 类 |
| 手眼标定方法 | OpenCV `CALIB_HAND_EYE_TSAI` |
| 标定样本数量 | 27 组 |
| 手眼标定平移误差（相对仿真真值） | 3.862 mm |
| 手眼标定旋转误差（相对仿真真值） | 0.516° |
| 最终色块尺寸误差 | < 1 mm |
| 最终色块位置定位误差 | < 4 mm |

> 手眼标定误差由 `check_anwser.py` 将标定结果与 URDF/Gazebo 真值变换进行比较得到；色块尺寸和位置误差为完成手眼标定后的视觉定位对比结果。

## 系统架构

```mermaid
flowchart LR
    subgraph SIM["Gazebo 仿真环境"]
        CAM["RGB-D 相机"]
        ROBOT["UR5 机械臂 + 二指夹爪"]
        BLOCK["红 / 绿 / 蓝色块"]
    end

    subgraph PERCEPTION["视觉感知"]
        RGB["/camera/image_raw"]
        DEPTH["/camera/depth/image_raw"]
        DETECTOR["color_detector<br/>HSV + 轮廓 + 深度定位"]
        CALIB["hand_to_eye.py<br/>棋盘格 + solvePnP + Tsai"]
        MATRIX["ur5_hand_to_eye_calibration.json<br/>T_cam2base"]
    end

    subgraph CONTROL["规划与控制"]
        COMMANDER["commander_template"]
        MOVEIT["MoveIt 2 / move_group"]
        ARM["arm_controller"]
        GRIPPER["gripper_controller"]
        BROADCASTER["joint_state_broadcaster"]
    end

    CAM --> RGB
    CAM --> DEPTH
    RGB --> DETECTOR
    DEPTH --> DETECTOR
    CALIB --> MATRIX
    MATRIX --> DETECTOR
    DETECTOR -->|"/color_coordinates"| COMMANDER
    COMMANDER --> MOVEIT
    MOVEIT --> ARM
    MOVEIT --> GRIPPER
    ARM --> ROBOT
    GRIPPER --> ROBOT
    ROBOT --> BROADCASTER
    BROADCASTER -->|"/joint_states"| MOVEIT
```

## 工作流程

1. `robot_state_publisher` 读取 URDF/Xacro 并发布机器人模型；`gazebo_ros2_control` 启动控制器管理器。
2. Gazebo 相机插件发布 RGB、深度和相机信息话题。
3. `color_detector` 对同步后的 RGB-D 图像进行 HSV 分割、形态学处理和轮廓检测。
4. 视觉节点利用相机内参、深度图和手眼标定矩阵计算色块在 `base_link` 坐标系下的位置与宽度。
5. `commander_template` 接收 `/color_coordinates`，从当前可见目标中选择色块并执行抓取与放置流程。
6. MoveIt 2 完成运动规划，`arm_controller` 和 `gripper_controller` 将轨迹发送到 Gazebo 执行。
7. `joint_state_broadcaster` 持续发布关节状态，为 MoveIt 2 和 TF 更新提供反馈。

## 视觉定位与手眼标定

### 色块定位

颜色检测使用 HSV 阈值分割和轮廓检测，并对 RGB 图像与 `32FC1` 深度图进行近似时间同步。当前目标位置估计公式为：

```text
W = w · d / f_x
Z = d + W / 2
X = (u - c_x) · d / f_x
Y = (v - c_y) · d / f_y

p_base = T_cam2base · [X, Y, Z, 1]^T
```

其中，`(u, v)` 为色块中心像素坐标，`w` 为像素宽度，`d` 为色块中心处深度，`T_cam2base` 为相机坐标系到机械臂基坐标系的齐次变换矩阵。

### 手眼标定

`hand_to_eye.py` 采用 eye-to-hand 标定流程：

- 棋盘格内角点：7×6；
- 单个方格尺寸：20 mm；
- 使用 `findChessboardCorners` 和 `cornerSubPix` 提取并优化角点；
- 使用 `solvePnP` 估计标定板相对于相机坐标系的位姿；
- 使用 `cv2.calibrateHandEye(..., CALIB_HAND_EYE_TSAI)` 求解相机到机械臂基坐标系的变换；
- 保存 `T_cam2base`、相机内参、畸变参数、样本数量及求解方法。

标定结果默认保存到：

```text
~/.ros/ur5_hand_to_eye_calibration.json
```

`color_detector` 从功能包配置目录加载：

```text
src/my_robot_vision/config/ur5_hand_to_eye_calibration.json
```

仓库中已包含当前仿真环境使用的一组 27 样本标定结果。

## 目录结构

```text
.
├── README.md
└── src
    ├── ur5_pkg/                    # UR5、夹爪、相机模型与 Gazebo 配置
    ├── my_robot_bringup/           # 仿真世界、控制器参数与系统启动
    ├── my_robot_moveit_config/     # MoveIt 2 规划与 RViz 配置
    ├── my_robot_vision/            # 颜色检测、手眼标定与误差检查
    ├── my_robot_commander_cpp/     # C++ 抓取与放置任务节点
    ├── ur5_interfaces/             # 色块、位姿和关节消息接口
    └── gazebo-pkgs-humble/         # Gazebo 抓取插件及依赖
```

## 运行环境

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic 11
- MoveIt 2
- `ros2_control` / `gazebo_ros2_control`
- Python 3.10
- OpenCV、NumPy、SciPy

建议安装 ROS 2 Desktop 及以下依赖：

```bash
sudo apt update
sudo apt install -y \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-moveit \
  ros-humble-cv-bridge \
  ros-humble-message-filters \
  ros-humble-tf-transformations \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-opencv \
  python3-numpy \
  python3-scipy
```

## 构建

```bash
git clone https://github.com/yyyjj33/UR5-block-sorting.git
cd UR5-block-sorting

source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install

source install/setup.bash
```

## 运行分拣任务

打开三个终端，并在每个终端中加载环境：

```bash
source /opt/ros/humble/setup.bash
source ~/UR5-block-sorting/install/setup.bash
```

### 终端 1：启动 Gazebo、MoveIt 2 与 RViz

```bash
ros2 launch my_robot_bringup ur5_arm.launch.xml
```

该启动文件会加载 UR5 模型、`table.world`、三个控制器、`move_group` 和 RViz，并启用仿真时间。

### 终端 2：启动视觉定位节点

```bash
ros2 run my_robot_vision color_detector
```

### 终端 3：启动抓取与分拣任务节点

```bash
ros2 run my_robot_commander_cpp commander_template
```

节点启动后会订阅 `/color_coordinates`。检测到目标色块后，将依次执行预抓取、下降、夹持确认、提升、转移、放置和复位等动作。

## 复现手眼标定

1. 在仿真场景中加载棋盘格，并保证相机能够清晰看到全部 7×6 内角点。仓库中的 `src/my_robot_bringup/worlds/zhang_C.world` 提供了标定用棋盘格模型。
2. 运行标定采集节点：

   ```bash
   ros2 run my_robot_vision hand_to_eye
   ```

3. 每调整一次棋盘格或相机视角，按回车采集一组数据。代码要求至少 10 组，实际建议采集 15 组以上。
4. 输入 `solve` 开始求解，输入 `quit` 退出。
5. 将生成结果复制到功能包配置目录：

   ```bash
   cp ~/.ros/ur5_hand_to_eye_calibration.json \
     src/my_robot_vision/config/ur5_hand_to_eye_calibration.json

   colcon build --packages-select my_robot_vision --symlink-install
   source install/setup.bash
   ```

6. 与 URDF/Gazebo 真值对比标定误差：

   ```bash
   ros2 run my_robot_vision check_anwser
   ```

## 主要话题与接口

| 类型 | 名称 | 说明 |
| --- | --- | --- |
| 订阅 | `/camera/image_raw` | RGB 图像 |
| 订阅 | `/camera/depth/image_raw` | `32FC1` 深度图像 |
| 订阅 | `/camera/camera_info` | 相机内参与畸变参数 |
| 发布 | `/color_coordinates` | `ur5_interfaces/msg/Blocks`，包含颜色、位置和宽度 |
| 发布 | `/joint_states` | 机械臂与夹爪关节状态 |
| 订阅 | `/open_gripper` | 手动控制夹爪开合 |
| 订阅 | `/gotojoint_arm` | 关节空间目标测试 |
| 订阅 | `/gotopose_arm` | 位姿目标与笛卡尔路径测试 |

查看视觉输出：

```bash
ros2 topic echo /color_coordinates
```

查看关节状态：

```bash
ros2 topic echo /joint_states
```

## 调试工具

| 命令 | 功能 |
| --- | --- |
| `ros2 run my_robot_vision color_detector` | 启动色块检测与坐标发布 |
| `ros2 run my_robot_vision hand_to_eye` | 采集棋盘格数据并求解 hand-eye 变换 |
| `ros2 run my_robot_vision check_anwser` | 对比标定结果与仿真真值 |
| `ros2 run my_robot_vision check_depth` | 检查深度图中心像素 |
| `ros2 run my_robot_commander_cpp test_moveit` | 测试 MoveIt 2 关节、位姿和笛卡尔规划 |
| `ros2 run my_robot_commander_cpp commander_template` | 启动自动分拣任务节点 |

## 常见问题

### 相机没有图像话题

确认 `camera.xacro` 已加载 `libgazebo_ros_camera.so` 插件，并使用以下命令检查：

```bash
ros2 topic list | grep camera
```

### 控制器启动失败

确认 Gazebo 已完成机器人模型加载，再检查控制器状态：

```bash
ros2 control list_controllers
```

`joint_state_broadcaster`、`arm_controller` 和 `gripper_controller` 应为 active 状态。

### 视觉节点找不到手眼标定文件

确认标定文件位于 `src/my_robot_vision/config/ur5_hand_to_eye_calibration.json`，并重新构建和加载工作空间：

```bash
colcon build --packages-select my_robot_vision --symlink-install
source install/setup.bash
```

### MoveIt 2 规划失败

检查 RViz 中的机器人状态、目标位姿和碰撞场景，确认 `/joint_states` 与 TF 持续更新，并检查终端中的规划失败原因。

## 已知限制

- 当前项目仅在 Gazebo 仿真环境中验证，尚未迁移至真实机械臂。
- 色块定位依赖有效的深度值与相机视野，并采用“深度加半宽度补偿”的简化中心估计方式。
- 当前任务调度使用布尔状态标志，同一时间只执行一个抓放任务，尚未实现多目标队列。
- 手眼标定结果与仿真相机模型相关；更换世界、相机模型或安装位姿后需要重新标定。

## 作者

GitHub：[yyyjj33](https://github.com/yyyjj33)

项目仓库：[UR5-block-sorting](https://github.com/yyyjj33/UR5-block-sorting)
