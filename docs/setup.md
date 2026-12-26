# 01　从车体检查到 ROS 数据

## 复现基线

最终使用普通轮 LIMO，前轮朝正并锁定，两侧机械锁销到位，底盘反馈为差速模式 0。早期实验的麦轮程序用了横向速度，无法原样迁移到这台车。阿克曼模式也不能直接运行这里的差速路线。先依照对应车型手册在断电状态检查机械配置，再看底盘反馈，不要只改上位机参数冒充底盘模式。

| 项目 | 本车记录 | 换车需要核对 |
|---|---|---|
| 计算平台 | Jetson Nano，Ubuntu 18.04，ROS Melodic | 使用能正常启动底盘的厂商镜像，先保留原系统备份 |
| 底盘 | 板载串口 /dev/ttyTHS1，460800 波特 | 端口和速率由底盘驱动管理，不再打开第二个串口进程 |
| 车体模型 | 长 0.322 m，宽 0.220 m | 量实际最外缘，包含突出件。模型尺寸来自项目设定 |
| 定位输入 | 底盘速度与 IMU 四元数 | 车头朝正，测试前进方向和左转航向符号 |
| 辅助传感器 | 最终车辆激光雷达未取得有效扫描 | 跑图不依赖激光、相机、麦克风或外部定位 |

仓库从**已有可工作的 ROS 底盘驱动**开始。没有针对裸板的刷机脚本。IMU 和编码器通过底盘驱动提供，不要求按本文拆线。请用原配电池、线束与车载供电，固定好电池，避免线缆接触轮子。

## 车载软件检查

在车上运行，按你的工作空间调整第二条路径。本项目没有捆绑 ROS 二进制或定制消息包。

```bash
source /opt/ros/melodic/setup.bash
source ~/agilex_ws/devel/setup.bash
echo "$ROS_DISTRO"
rospack find limo_base
python3 -c 'import rospy; from nav_msgs.msg import Odometry; from sensor_msgs.msg import Imu; from geometry_msgs.msg import Twist; from std_msgs.msg import String; from limo_base.msg import LimoStatus'
rosnode list
rostopic info /cmd_vel
rostopic echo -n 1 /limo_status
rostopic echo -n 1 /imu
rostopic echo -n 1 /odom
```

本机镜像的 Python 3 可以导入这些模块。其他 Melodic 镜像可能只配置了 Python 2 消息依赖。若导入失败，先确认执行终端与驱动使用相同的工作空间，检查 Python 3 的 rospy、roslib、catkin_pkg 和生成的 limo_base 消息，再启动网页。不要为此替换系统默认 Python。

若 ROS Master 或驱动未启动，使用本车配套的启动文件。用下列命令定位发行包中的 launch 文件，再按厂商配置选择普通轮底盘启动项。已经看到 /limo_base_node 时不要重复启动。

```bash
find "$(rospack find limo_base)" -name '*.launch'
rosparam get /limo_base_node/use_mcnamu
rostopic hz /odom
# Ctrl+C 后再测下一项
rostopic hz /imu
```

| 话题 | 消息类型 | 放行依据 |
|---|---|---|
| /limo_status | limo_base/LimoStatus | motion_mode=0、control_mode=1、vehicle_state=0、error_code=0 |
| /odom | nav_msgs/Odometry | 持续更新，静止速度接近零 |
| /imu | sensor_msgs/Imu | 朝向有效，静止不明显漂移 |
| /cmd_vel | geometry_msgs/Twist | 发车前无发布者，执行时只有一个底盘订阅者 |

use_mcnamu 是本车驱动的实际拼写。若启用强制覆盖，执行器会拒绝运行。先查明其他遥控或网页节点的作用，再在原控制端结束任务。

## 标定清单

1. 在地面贴起点、车身中线与终点基准，车轮检查完毕后对齐 R00。前方对应编号图下方。
2. 静止检查 IMU，再用已验证的低速控制方式分别观察前进和左转。检查正向速度为正、左转相对航向为正。若不符，先排查坐标和驱动。
3. 用卷尺量前进距离、左右偏移和停车余量。每次保持同一个车身参考点，左偏为正。重复三次后再决定补偿。示例 +3° 只适用于原车。
4. 先试单段，再试包含一个弯的前缀，最后过连接通道。每次改变一个参数，记录地面、载荷、电池状态和实际结果。
