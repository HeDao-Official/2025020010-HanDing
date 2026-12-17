# Week3 实验报告：ROS 2 服务通信、TF2 坐标系变换、RViz2 可视化与 Gazebo 仿真回放
**姓名**：丁晗  
**组别**：组X  
**学号**：2025020010  
**实验环境**：Ubuntu 22.04 LTS + ROS 2 Humble

---

## 一、实验目的

- 掌握 ROS 2 自定义服务接口（`.srv`）的定义与编译方法，理解**服务通信（Service / Client）**的同步请求-响应机制。
- 掌握 **TF2** 坐标系管理系统的原理，能够编写动态 TF 广播节点与静态 TF 启动文件（Launch），构建完整的机器人三维坐标系树。
- 熟练使用 **RViz2** 进行坐标系可视化，深入理解切换全局参考系（`Fixed Frame`）背后的坐标逆变换原理。
- 掌握使用 **URDF / Xacro** 构建四轮差速小车模型与 **Gazebo** 仿真场景的方法，能够通过键盘遥控机器人并利用 **`ros2 bag`** 完成运动数据的录制与离线回放。

---

## 二、实验环境

- **操作系统**：Ubuntu 22.04 LTS
- **ROS 版本**：ROS 2 Humble
- **工作空间**：`~/colcon_ws`（使用 `colcon` 构建工具）
- **核心工具与依赖**：`VS Code`、`rviz2`、`gazebo`（Gazebo Classic 11）、`tf2_ros`、`tf2_tools`、`xacro`、`robot_state_publisher`、`teleop_twist_keyboard`、`ros2 bag`

> **环境适配说明**：本实验全程基于 **ROS 2 Humble** 完成。与 ROS 1 相比，ROS 2 使用 `ament_cmake` / `ament_python` 与 `colcon build` 替代 `catkin_make`，使用 Python 编写 `.launch.py` 启动文件，且在 Gazebo Classic 仿真中通过 `libgazebo_ros_diff_drive.so` 插件配合 `<num_wheel_pairs>2</num_wheel_pairs>` 参数实现四轮差速控制。

---

## 三、实验内容与实现过程

### 任务一：自定义服务接口与 Python 服务端/客户端通信

#### 1. 原理与功能说明
服务通信（Service）采用**一问一答**的客户端/服务端模式：
- **接口定义（`tutorial_interfaces`）**：通过 `AddTwoInts.srv` 约定请求数据（两个 64 位整数 `a`、`b`）与响应数据（求和结果 `sum`），利用 `ament_cmake` 与 `rosidl_default_generators` 在编译时生成 Python 可调用的接口代码。
- **服务端与客户端（`py_srvcli`）**：服务端注册名为 **`add_two_ints`** 的服务并挂起等待；客户端从命令行读取两个整数发送异步请求，等待服务端计算返回结果后打印输出。

#### 2. 关键命令与核心源码

**创建功能包与编译验证**：
```bash
cd ~/colcon_ws/src
ros2 pkg create --build-type ament_python py_srvcli --dependencies rclpy tutorial_interfaces
cd ~/colcon_ws
colcon build --packages-select tutorial_interfaces py_srvcli
source ~/colcon_ws/install/setup.bash
ros2 interface show tutorial_interfaces/srv/AddTwoInts
```

**服务端核心代码（`add_two_ints_server.py`）**：
```python
from tutorial_interfaces.srv import AddTwoInts
import rclpy
from rclpy.node import Node

class AddTwoIntsServer(Node):
    def __init__(self):
        super().__init__('add_two_ints_server')
        self.srv = self.create_service(
            AddTwoInts, 'add_two_ints', self.add_two_ints_callback
        )
        self.get_logger().info('AddTwoInts 服务端已启动，等待请求...')

    def add_two_ints_callback(self, request, response):
        response.sum = request.a + request.b
        self.get_logger().info(
            f'收到请求: a={request.a}, b={request.b} -> 返回 sum={response.sum}'
        )
        return response
```

**双终端联调命令**：
```bash
# 终端 1：启动服务端
source ~/colcon_ws/install/setup.bash
ros2 run py_srvcli server

# 终端 2：启动客户端发送请求
source ~/colcon_ws/install/setup.bash
ros2 run py_srvcli client 3 5
```

#### 3. 运行结果与现象说明
编译后运行 `ros2 interface show` 正确显示了 `int64 a`、`int64 b` 与 `int64 sum` 的定义结构。双终端联调时，客户端传入 `3` 和 `5`，服务端实时打印接收与响应日志，客户端成功输出 **`计算结果: 3 + 5 = 8`** 后正常退出。

#### 4. 实验截图

![任务一接口编译验证](<../img/截图 2026-12-18 04-43-32.png>)

![任务一服务端与客户端联调结果](<../img/截图 2026-12-18 04-51-33.png>)

---

### 任务二：构建机器人 3D TF2 坐标系树

#### 1. 原理与功能说明
TF2 系统用于维护机器人各部件之间的三维空间变换关系：
- **动态 TF（`pose_to_tf.py`）**：订阅小乌龟位姿话题 **`/turtle1/pose`**，将平面坐标 $(x, y)$ 与偏航角 $\theta$ 转换为四元数 $(0, 0, \sin(\theta/2), \cos(\theta/2))$，实时广播 **`odom` → `base_link`** 的动态变换。
- **静态 TF（`static_tf.launch.py`）**：通过 `tf2_ros` 的 `static_transform_publisher` 一次性发布车体到传感器（`camera_link`、`laser`、`imu_link`）的固定外参，并按 REP 103 规范通过四元数 `(-0.5, 0.5, -0.5, 0.5)` 完成 `camera_link` → `camera_optical_frame` 的光学坐标系对齐。

#### 2. 关键命令与核心源码

**动态 TF 回调核心逻辑（`pose_to_tf.py`）**：
```python
def pose_callback(self, msg: Pose):
    t = TransformStamped()
    t.header.stamp = self.get_clock().now().to_msg()
    t.header.frame_id = 'odom'
    t.child_frame_id = 'base_link'

    t.transform.translation.x = float(msg.x)
    t.transform.translation.y = float(msg.y)
    t.transform.translation.z = 0.0

    half_yaw = msg.theta * 0.5
    t.transform.rotation.z = math.sin(half_yaw)
    t.transform.rotation.w = math.cos(half_yaw)

    self.tf_broadcaster.sendTransform(t)
```

**启动与验收命令**：
```bash
# 分别在三个终端启动小乌龟、动态 TF、静态 TF
ros2 run turtlesim turtlesim_node
ros2 run robot_tf_demo pose_to_tf
ros2 launch robot_tf_demo static_tf.launch.py

# 生成 TF 树拓扑图并验证跨层级坐标查询
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo odom laser
```

#### 3. 运行结果与现象说明
- **`view_frames` 验收**：生成的 `frames.pdf` 完整呈现出 `odom → base_link → {laser, imu_link, camera_link → camera_optical_frame}` 的树状结构，无孤立节点。
- **`tf2_echo odom laser` 验收**：尽管代码中未直接发布 `odom` 到 `laser` 的变换，但 TF2 自动完成了链式级联计算，终端实时输出了叠加雷达偏移量后的精确三维坐标。

#### 4. 实验截图

![任务二TF树拓扑结构图](<../img/截图 2026-12-18 04-59-31.png>)

![任务二tf2_echo跨层级坐标查询](<../img/截图 2026-12-18 05-00-04.png>)

---

### 任务三：RViz2 坐标系可视化与参考系对比

#### 1. 原理与功能说明
在 RViz2 中切换 **`Global Options → Fixed Frame`** 并不会改变底层发布的 TF 数据，而是改变了三维网格原点 $(0,0,0)$ 所绑定的观察视角：
- **`Fixed Frame = odom`（地面视角）**：`odom` 固定在网格原点，观察到小车 `base_link` 带着所有传感器在场地内移动转向，适合分析全局运动轨迹。
- **`Fixed Frame = base_link`（随车视角）**：`base_link` 与所有静态传感器锁死在网格中心，TF2 底层自动对变换矩阵求逆（$T_{\text{base\_link} \to \text{odom}} = T_{\text{odom} \to \text{base\_link}}^{-1}$），使 `odom` 朝反方向相对移动，适合检查传感器安装与局部障碍物。

#### 2. 关键命令
```bash
# 启动 RViz2（配置 TF 与 Axes 插件）
rviz2

# 新开终端启动键盘控制小乌龟移动
ros2 run turtlesim turtle_teleop_key
```

#### 3. 运行结果与现象说明
使用方向键控制小乌龟移动并转向后，在 **`odom`** 参考系下可清晰看到 `odom` 位于原点不动、车身传感器组向外移动；将参考系切换为 **`base_link`** 后，车身与传感器组立刻居中静止，`odom` 坐标轴发生反向偏移与旋转，与理论分析完全一致。

#### 4. 实验截图

![任务三odom参考系视角](<../img/截图 2026-12-18 05-17-13.png>)

![任务三base_link参考系视角](<../img/截图 2026-12-18 05-17-31.png>)

---

### 任务四：Gazebo 四轮小车仿真与 `ros2 bag` 离线回放

#### 1. 原理与功能说明
- **模型与场景（`dt_mini_sim`）**：使用 **Xacro** 宏编写底盘尺寸为 `0.40 × 0.24 × 0.10 m` 的四轮差速小车 `dt_mini.urdf.xacro`，挂载 `libgazebo_ros_diff_drive.so` 驱动插件（订阅 `/cmd_vel`，发布 `/odom` 与 `/tf`）；同时编写包含立方体、圆柱与矮墙的 `week3_world.world` 仿真场景。
- **数据录制与离线回放**：通过 `teleop_twist_keyboard` 遥控小车绕障碍行驶，使用 **`ros2 bag record`** 录制 `/cmd_vel`、`/odom`、`/tf`、`/tf_static` 话题；随后彻底关闭 Gazebo，在纯离线环境下通过 **`ros2 bag play`** 将数据回放至 RViz2 重现完整轨迹。

#### 2. 关键命令
```bash
# 1. 编译并启动 Gazebo 仿真场景与四轮小车
cd ~/colcon_ws && colcon build --packages-select dt_mini_sim
source ~/colcon_ws/install/setup.bash
ros2 launch dt_mini_sim week3_gazebo.launch.py

# 2. 录制运动数据包并启动键盘遥控
mkdir -p ~/colcon_ws/bag_output && cd ~/colcon_ws/bag_output
ros2 bag record -o week3_run /cmd_vel /odom /tf /tf_static
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 3. 验证数据包信息
ros2 bag info ~/colcon_ws/bag_output/week3_run

# 4. 关闭 Gazebo 后，在 RViz2 中离线回放轨迹
ros2 bag play ~/colcon_ws/bag_output/week3_run
```

#### 3. 运行结果与现象说明
Gazebo 成功加载了带障碍物的仿真场地与蓝色四轮小车 `dt_mini`，通过键盘顺利遥控小车绕行并录制了包含完整 `/cmd_vel`、`/odom`、`/tf` 消息的数据包。彻底关闭 Gazebo 后，运行 `ros2 bag play` 并在 RViz2 中添加 `TF` 与 `Odometry` 插件，成功在离线状态下重现了小车完整的连续箭头运动轨迹与朝向变化。

#### 4. 实验截图

![任务四Gazebo仿真场景与四轮小车](<../img/截图 2026-12-18 05-25-56.png>)

![任务四RViz2离线回放运动轨迹](<../img/截图 2026-12-18 05-35-55.png>)

---

## 四、实验遇到的问题与解决方案

1. **新开终端运行自定义节点时提示找不到功能包**
   - **原因**：每个新打开的终端默认只加载系统级 ROS 2 环境，未加载当前工作空间 `~/colcon_ws/install` 下新编译的功能包路径。
   - **解决方法**：在每个新终端运行节点前，先执行 `source ~/colcon_ws/install/setup.bash`。

2. **RViz2 启动后只看到灰色网格，看不到任何坐标轴**
   - **原因**：RViz2 默认配置中仅启用了 `Grid` 插件，未手动添加 `TF` 和 `Axes` 显示插件，且默认视角距离（`Distance`）过远。
   - **解决方法**：点击左侧面板 **Add** 依次添加 `TF`（勾选 `Show Names` 和 `Show Axes`）与 `Axes`（绑定至 `camera_link`），并用鼠标滚轮拉近视角。

3. **实验过程中误关小乌龟窗口，导致位姿数据中断**
   - **原因**：关闭图形窗口直接终止了 `turtlesim_node` 节点，使 `/turtle1/pose` 停止发布。
   - **解决方法**：无需重启其他节点，只需在终端中重新执行 `ros2 run turtlesim turtlesim_node`，后台运行的 `pose_to_tf`、`static_tf` 与 RViz2 随即自动恢复连接。

4. **RViz2 离线回放 `ros2 bag` 时画面拥挤，粗大箭头与文字遮挡轨迹**
   - **原因**：多余勾选的 `Axes` 插件默认绘制 1 米长坐标轴，且 `Odometry` 箭头默认长度和 `TF` 标签比例（`Marker Scale = 1`）相对于 0.40 m 的小车过大。
   - **解决方法**：取消勾选 `Axes` 插件；将 `TF` 的 **`Marker Scale`** 调小至 **`0.3`**；将 `Odometry` 的箭头尺寸缩小（`Shaft Length = 0.2`、`Head Length = 0.1`），并拉远俯视视角后重新回放，轨迹画面立刻清晰。

---

## 五、实验总结与心得

通过本周的四个递进式实验，我系统掌握了 ROS 2 中从基础通信到物理仿真的完整开发链路：
- **通信机制对比**：通过亲手实现 `AddTwoInts` 服务，明确了 Service（同步请求-响应）与 Topic（异步持续广播）在应用场景上的本质区别。
- **空间坐标思维**：搭建动态与静态结合的 TF2 树并在 RViz2 中切换 `odom` 与 `base_link` 参考系，直观理解了多传感器外参标定、光学坐标系对齐以及坐标逆变换的核心原理。
- **仿真与数据闭环**：从编写 Xacro 机器人模型、搭建 Gazebo 障碍物场景，到使用 `ros2 bag` 录制并离线回放轨迹，体会到了仿真环境与数据包回放在机器人算法调试中的高效率与可复现性。

后续计划在此基础上，为 `dt_mini` 小车进一步添加激光雷达（LiDAR）与深度相机仿真插件，结合 SLAM 与 Nav2 导航框架开展自主建图与路径规划实验。