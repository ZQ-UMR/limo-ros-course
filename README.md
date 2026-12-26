# LIMO 移动机器人实战 · 从底盘到双地图全程

用 ROS 1、普通轮差速底盘、IMU 与轮速里程计，让一台 LIMO 从右侧车库出发，经过两个红锥桶附近，穿过错位通道，停入左侧车库。

**13 段路线 · 19.18 m 标称折线 · 最近两次相同配置完成时间 50.38 s 和 50.27 s**

本仓库公开课程项目 V5.3 的控制算法、网页控制台、独立终端入口和三次脱敏运行记录。想了解算法可以只用电脑，想复现实车请先完成标定。

[硬件与 ROS 环境](docs/setup.md) · [网页调试与终端运行](docs/operation.md) · [控制原理与排障](docs/engineering.md) · [实测数据](examples/results.json)

![第三次实测的航迹推算和车速曲线](docs/run.svg)

## 先在电脑上复现

用 Python 3.10 或 3.11，无需安装 ROS 或第三方 Python 包。在仓库根目录执行以下命令。

```bash
git clone https://github.com/ZQ-UMR/limo-ros-course.git
cd limo-ros-course
python -m unittest -v
python analyze.py
python web_final.py
```

打开 [本地控制台](http://127.0.0.1:8781/)。默认离线，导入 [examples/v53.json](examples/v53.json) 可查看当时的比赛参数。导入会覆盖本地编辑计划并自动备份，实车请先读操作手册。网页不需要外部 CDN。

测试会把 2,717 帧历史位姿和速度反馈逐帧交给控制器，核对前进、横移和转向指令。它能发现代码回归，不能预测换车后的轮胎打滑。

## 实验记录

| 复测 | 第 11 段 L01 → L04 | 完成段数 | 程序用时 | 弯中平均实测速度 |
|---|---:|---:|---:|---:|
| [1](examples/run1.csv) | 1.44 m | 13 | 50.243 s | 0.199 m/s |
| [2](examples/run2.csv) | 1.41 m | 13 | 50.379 s | 0.198 m/s |
| [3](examples/run3.csv) | 1.41 m | 13 | 50.265 s | 0.198 m/s |

三次均值 50.296 s，极差 0.136 s。现场操作者记录三次零扣分。计时来自车载结果文件，包含停车收尾，不含起步前的静态航向标定。CSV 末帧早于程序结束。第一轮路线长 3 cm，后两轮才是同一锁定配置。示例 CSV 仅保留相对时间、局部坐标、运动量和告警，单位为秒、米、m/s、rad/s，航向角为度。

## 如何读代码

| 从哪里开始 | 负责什么 |
|---|---|
| [plan.py](plan.py) / [map.svg](map.svg) | 节点顺序、方向、长度校验及路线编译 |
| [motion_estimate.py](motion_estimate.py) | IMU 航向与车体速度积分、原始坐标跳变诊断 |
| [differential_core.py](differential_core.py) / [speed_profile.py](speed_profile.py) | 直线纠偏、加减速、停车判定 |
| [rolling_core.py](rolling_core.py) | 圆弧衔接、转向响应和出弯回正 |
| [web_final.py](web_final.py) / [robot_bridge.py](robot_bridge.py) | 离线编辑、ROS 检查、手动启动、下载记录 |
| [course.py](course.py) / [run_final.py](run_final.py) | 锁定路线、启动检查、车载执行与日志 |

**适用范围**　本项目依赖已知路线、固定起点和受控场地。地图上的车标由分段进度投影得到。系统没有实时识别锥桶、障碍物、黄线或地图边界的能力。换车、换轮、换地面后需要重新标定。不要在人员通行区域试跑。

公开版默认低速且未确认路线，检测到其他速度发布者会拒绝运行。原车使用的免口令局域网启动脚本、自动清理其他发布者和后台自动确认发车均未随仓库发布。公开版终端使用前台确认，保留单独停止入口。上述入口做过离线验证，尚未以此打包形式上车复测。

[参与贡献](CONTRIBUTING.md) · [MIT 许可证](LICENSE)。仅涵盖本仓库原创内容，底盘驱动、厂商镜像和课程材料不随项目分发。
