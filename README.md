# 移动机器人多点巡检与避障

差速小车在货架之间巡检四个点，车头激光测距，里程计记录位置。遇到占道货物时，默认停车等待；也可以让小车保留已经看到的占位框，为同一巡检点最多重算两次路线。

## 演示视频

第 8 版，2560 × 1440，无音轨。点预览可以打开完整 MP4。

### 原生仿真：一拍和三拍

[![一拍和三拍的预览](作品演示/第8版/原生仿真/一拍和三拍预览.webp)](https://raw.githubusercontent.com/conan-wx/ros2-inspection-robot/main/%E4%BD%9C%E5%93%81%E6%BC%94%E7%A4%BA/%E7%AC%AC8%E7%89%88/%E5%8E%9F%E7%94%9F%E4%BB%BF%E7%9C%9F/%E4%B8%80%E6%8B%8D%E5%92%8C%E4%B8%89%E6%8B%8D.mp4)

同一个行人走开又折返。左边的小车看见第一拍净空便起步，右边在等第三拍。画面取自 ROS 2 Humble 双节点的逐帧记录。 [下载完整 MP4](https://raw.githubusercontent.com/conan-wx/ros2-inspection-robot/main/%E4%BD%9C%E5%93%81%E6%BC%94%E7%A4%BA/%E7%AC%AC8%E7%89%88/%E5%8E%9F%E7%94%9F%E4%BB%BF%E7%9C%9F/%E4%B8%80%E6%8B%8D%E5%92%8C%E4%B8%89%E6%8B%8D.mp4)

### 三维短片：等三拍

[![等三拍的预览](作品演示/第8版/三维短片/等三拍预览.webp)](https://raw.githubusercontent.com/conan-wx/ros2-inspection-robot/main/%E4%BD%9C%E5%93%81%E6%BC%94%E7%A4%BA/%E7%AC%AC8%E7%89%88/%E4%B8%89%E7%BB%B4%E7%9F%AD%E7%89%87/%E7%AD%89%E4%B8%89%E6%8B%8D.mp4)

镜头贴近车头的激光走廊：前两拍没扫到人，第三拍人又回来了。片尾换到另一组始终占道的试验。 [下载完整 MP4](https://raw.githubusercontent.com/conan-wx/ros2-inspection-robot/main/%E4%BD%9C%E5%93%81%E6%BC%94%E7%A4%BA/%E7%AC%AC8%E7%89%88/%E4%B8%89%E7%BB%B4%E7%9F%AD%E7%89%87/%E7%AD%89%E4%B8%89%E6%8B%8D.mp4)

[试验与复现](说明文档/行人折返.md) · [两片的重放方法](作品演示/第8版/如何重放.md) · [历版录像](作品演示/README.md)

## 行人走开又折返

同一条行人轨迹，两种起步规则。一帧组前移 6 cm 后再次停车；三帧组原地等到 7.2 s，随后和一帧组一样走完四个点。行人一直占道时，两组都在 13.9 s 退出，没有到达任何检查点。三帧确认是可选项，默认策略不变。这里记录的是仿真中的起步时机，未测得净距改善，也没有实车测试。

## 两处货物挡路

第一件货挡在去第一个巡检点的直路上，第二件挡在第一次算出的旁路上。两组都在 4.0 s 改道。允许再试一次的小车在 10.6 s 算出第二条旁路，56.6 s 完成四点；只能改一次的小车停在第二件货前，20.5 s 超时退出，一个点也没到。 [试验与复现](说明文档/两处占道.md)

## 固定货物挡住通道

同一件货物挡在转运区，沿用原策略时，底盘等满 12 秒后退出；打开绕行后，3.3 秒重新规划，78.2 秒按顺序走完四点。货物挡住唯一的窄口时，同一策略不发出继续前进的指令。[五组对照与复现命令](说明文档/固定占道绕行.md)

## 首版仓库的三组仿真

| 工况 | 状态 | 到点 | 仿真用时 | 最小采样净距 |
| --- | --- | ---: | ---: | ---: |
| [无横穿](试验结果/无横穿/指标.json) | 完成 | 4/4 | 47.4 s | 0.260 m |
| [行人横穿](试验结果/巡检/指标.json) | 让行 4.8 s 后继续 | 4/4 | 52.7 s | 0.260 m |
| [持续占道](试验结果/持续占道/指标.json) | 停车并结束 | 0/4 | 13.1 s | 0.406 m |

净距按仿真车体边缘计算。[试验判据](说明文档/试验判据.md) · [导航与消息接口](说明文档/巡检仿真.md) · [独立轨迹校核](自动测试/核对巡检轨迹.py)

## 复现

### 离线仿真

使用 Python 3，不需要 ROS 或图形桌面。从仓库根目录运行：

```bash
PYTHONPATH=程序源码/inspection_patrol \
  python3 -m inspection_patrol.core --case crossing --output 复现输出/横穿
PYTHONPATH=程序源码/inspection_patrol \
  python3 -m inspection_patrol.core --case blocked --output 复现输出/占道
```

三组一键重跑并核对随仓库发布的指标：

```bash
python3 复现工具/巡检验收.py --输出 复现输出/离线
python3 -m unittest discover -s 自动测试 -v
```

### 在 ROS 2 Humble 中运行

在 Ubuntu 22.04 安装 [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html)、`ros-humble-launch-ros` 和 `python3-colcon-common-extensions`，从仓库根目录运行：

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths 程序源码 --packages-select inspection_patrol
source install/setup.bash
unset ROS_LOCALHOST_ONLY
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/复现工具/同机共享内存.xml"
ros2 launch inspection_patrol patrol.launch.py case:=crossing output:="$PWD/复现输出/ROS巡检"
```

仿真节点发布里程计与激光扫描；巡检节点订阅这两路消息，从 `/inspection/sim/cmd_vel` 发速度指令。两节点在同一台机器上通过 Fast DDS 共享内存交换 ROS 消息。试验用官方 Humble/Jammy 环境编译并启动两个进程，横穿与持续占道均按表中结果结束，另确认扫描中断时不沿用旧速度。[ROS 2 实际运行记录](试验结果/ROS运行/README.md)这个版本用已知地图，不包含建图或实机导航。

## 感知中断试验

第 2 版增加 28 次离线注入试验。噪声叠加三次丢帧时，停车并确认恢复数据的策略在 6/6 次仿真中到齐四点。[结果与复现](说明文档/感知中断与恢复.md)

## 同机并行巡检

第 3 版允许设置独立命名空间。实测在同一 DDS 域，两组巡检可并行；移除乙的导航器后，乙保持在起点，甲仍完成四点。[双会话验收](说明文档/双会话并行.md)

这是通信隔离试验，不是多机器人在同一场地协同避障。

## 制动延时试验

第 4 版单独比较量测延时、执行反应和减速度。在相同慢速横穿工况中，仅增加 200 ms 量测延时，结果从最小净距 8.4 cm 变成刹停前接触。试验用 0.90 m/s 压力工况，未调整巡检的 0.62 m/s 上限。[参数、失败记录与复现](说明文档/制动距离和采样延时.md)

## 转运区巡检

转运区有两排横置货架，第三个检查点设在两排之间。从第二点直接开向第三点会撞上货架，底盘先沿端头绕行，再进入中间通道。仿真中，行人横穿时停车 4.5 秒，58.3 秒走完四点；行人一直占道时，车停在第一点之前。

![转运区仿真路线](试验结果/转运区/巡检路线.svg)

[两张地图、轨迹与复现命令](说明文档/转运区巡检.md) · [逐帧轨迹](试验结果/转运区/巡检/轨迹.csv)

## 底盘设计

[台架设计](台架设计/README.md)包含底板、驱动轮、雷达支架、接线、料表和校准步骤。实体底盘未采购、未装配；仿真成绩不作为实车制动或安全认证。

[版本记录](版本记录.md)
