# ROV_Control

自研 ROV 规划与控制学习工程。算法、节点、测试使用 C++；自有启动文件统一为 XML 内容、`.launch` 后缀。

## 1. 系统目标与当前进度（2026-12-18）

**实艇使用前必须重新整定。** 本文的直线与 S 弯成绩来自 Hippo Gazebo。当前[预测模型](src/rov_control_core/config/hippo_prediction_demo.yaml)和[整套 NMPC 配置](src/rov_bringup/config/hippo_nmpc.yaml)均按 Hippo 仿真设定。实验室四桨 ROV 仅仿照 Hippo 搭建。该艇和八桨 AUV 均需用各自的实测数据建模、标定推进器、重新整定并验证控制器。

| 部分 | 当前状态 |
|---|---|
| 八桨 AUV 2.0 | [估计与回放](#auv2-live)和[笔记本到艇端的开环软件](#auv2-wired)已在 MEE 联调。Jetson 已回放实包，[12 月 25 日实机静置连续性未通过](#auv2-estimate-25)。6C 已完成[同号 AUX 配置和安装角核对](#auv2-bench-settings)。实网、手柄、浸深、输出波形及动力未验收。PID 留待后续 |
| A：边界、直线路径、进度投影、五次时间轨迹、未来参考 | 已实现，21 个 C++ 单元测试通过 |
| 固定水平 S 弯与 NMPC | 已在可见 Hippo Gazebo 用一次目标走完 0.40 m S 弯。默认直线，可选样条；两种起始深度、停止条件、实测误差与操作见[§17.8](#fixed-s-case) |
| B：状态适配、轨迹预览、XML 启动 | 已实现；新增 14 个单元测试通过，已在 Hippo Gazebo 运行 |
| C1：有限输入的执行通路、死区和方向核验 | 已实现，完成 Hippo 有限脉冲和停止/暂停核验，结果见 §9.6 |
| 水平到点：规划、轨迹跟踪、姿态与物理分配 | 已实现并完成原 Hippo Gazebo 闭环；新入口与实测结果见 §10 |
| 逐电机开环工具 MotorProbeNode | 已实现；软件接线验证与使用说明见 §11，尚未连接本项目真机 |
| USTROV 真机手柄开环 | 10-27 用户报告 lab 经网线连接 Pi，运行 core + joystick 完成开环操作；本次源码核对与接入边界见 §14 |
| 视觉基础 | 湿标定候选K/D及Pi单标签PnP已跑通；97帧记录见§13.13。0.3.0只读ROS接口已实现、23项软件测试通过；修复采集配置后用户确认RViz显示ID16并收到有效camera_pose，跨机视觉链已运行。测频含主动遮挡，持续可见帧率未单测。机体融合进度见§13.17，视觉控制尚未接入；视觉部署见§13.15 |
| 联合NMPC | 三批C++代码已交付。JIT数值对照见§17.6；现采用100ms更新、1.5s预测完成可见Gazebo实际输出：名义末窗误差2.97mm；限桨首次超期停止，复跑2.64mm。操作、函数数据流和实机接续统一见[§17.7](#nmpc-gazebo-use)。时序可靠性、同任务PD比较及目标机验证待完成 |
| 真机自动闭环 | 尚未实现/验收；当前用户设备仍为手柄开环与只读状态链 |
| 机体视觉与IMU/压力融合 | 已实现并由用户在Pi/lab运行；11-09压力/倾斜对齐通过，放宽参数已确认生效但仍未READY/home，随后发生IMU缺口故障。已补充诊断v2和首次故障保留，14项融合测试通过，待lab部署取具体阻塞数值，详§13.18 |

**现在可发布相对启动原点的XY目标，让四输入NMPC驱动Hippo水平到点。使用[§17.7](#nmpc-gazebo-use)的统一入口，先初始化控制器，再打开可见Gazebo，发送目标、查看运动并停止。** 原PD/LOS控制入口保留在§10作为后续对照，两套控制器分别运行。当前NMPC使用Gazebo真值反馈和Hippo推进器模型，深度仅预测/监测；实际ROV的反馈、时钟和执行器映射接续见§17.7末尾。

文档分工：

- 本 README：当前实现、数据流、构建启动、验证与排障。
- [总体设计](docs/PATH_TRACKING_DESIGN.md)：文件/函数接口与后续分批设计。
- [MPC 学习路线](docs/MPC_LEARNING_ROADMAP.md)：算法推导与开源工具选型。

## 2. 架构、源码与 Git

~~~text
Control_Sys_AUV/                  Git 主仓库
├── AGENTS.md                     本地工作约定，当前被忽略
├── .gitignore
├── USTROV/                       外部 Git 子模块，提供仿真和状态桥
└── ROV_Control/
    ├── src/rov_control_core/     纯 C++/Eigen 数学，不依赖 ROS
    ├── src/rov_control_ros/      C++ 状态适配、预览、有限输入试验、水平到点节点
    ├── src/rov_bringup/          XML .launch、YAML、RViz
    ├── docs/
    ├── build/batch_b/            本机构建产物，忽略
    ├── install-b/                本次安装空间，忽略
    └── log/                      编译/仿真日志、rosbag，忽略
~~~

| 内容 | 位置 |
|---|---|
| 唯一自研源码 | C:/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control |
| WSL 访问同一份源码 | /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control |
| 已构建的 WSL 外部依赖 | ~/rov_sim/USTROV/ustrov_ws |
| 仿真环境 | Ubuntu-24.04、ROS 2 Jazzy、Gazebo Harmonic |
| 既有仿真验收版本 / 主仓库已记录子模块提交 | b1208e50becb9f74d4d0dcd8637ac11e73d3672a |
| 10-27 本地 USTROV 工作树 HEAD | f22f64746c8d2cabe756f1bc52bb961703bcec29；子模块内部干净，但主仓库尚未记录这个新指针，见 §14 |

本次沿用用户建立的主仓库 + USTROV 子模块组织，没有改写上游。路径移动前的 build/install 可能含旧绝对路径，因此本次使用新 build/batch_b、install-b；旧产物未删除。正式 C++ 测试源码仍进入 Git，忽略的是测试结果和临时验证工具。维护者邮箱和许可证仍是 package.xml 中的明确占位。

## 3. 只读预览的运行流程与数据结构

~~~text
Hippo 物理模型 → ground_truth/odometry → fake_state_estimator
    → /uuv00/odometry
    → onOdometry() → StateAdapter::convert()
    → RobotState（p_W、q_WB、v_W、omega_B、stamp_ns）
                                 │
preview.yaml → PreviewConfig     │
start 服务 ──────────────────────┘
    → createTrajectory()
    → LinePathPlanner::plan() → LinePath
    → QuinticTrajectory::create() → 固定轨迹与 t0
    → makePathMessage() → planned_path → RViz

/clock → ROS 时间 → onTimer() → sample(now-t0)
    → ReferenceSample → reference_pose → RViz
RobotState + LinePath → projectProgress() → 实际进度
参考 + 实际进度 + 时效 + 阶段 → diagnostics → CLI / rosbag
~~~

关键约定：

- W=`map`，世界 z 向上；B=`vehicle_name/base_link`。m、s、rad。
- Odometry 的 pose 在 W、twist 在 B。适配器执行 `v_W=q_WB*v_B`；角速度保留 `omega_B`。
- ROS 时间决定参考进度；steady clock 检测有效消息接收中断。仿真暂停不能继续按实际时间播放轨迹。
- `start` 快照当前点和水平机头方向。默认 yaw≈90°，终点约为当前点加 `(0,0.2,0)`。路径不会随之后的实际漂移移动。
- `Path` 只用于显示；`ReferenceSample` 才同时包含位置、速度、加速度、姿态。后续控制器应读取后者。
- 起速/倾角执行门控不在本批：漂移中也能生成预览。预览成功不能作为控制可执行性证明。

阶段：

~~~text
WAIT_STATE → 收到并检查状态 → READY
READY/FINISHED → start → PREVIEW → 参考时间到 T → FINISHED
PREVIEW/FINISHED → stop → READY（状态不新鲜则等待）
非法状态 / 时效超限 / 时间倒退 → FAULT
FAULT → reset_fault → WAIT_STATE → READY → 用户再次 start
~~~

FAULT 锁存；恢复消息、恢复仿真或调用 stop 都不能绕过 reset_fault。FINISHED 只表示参考播放结束。stop/故障发布空 Path；RViz 可能仍保留上一根 Pose 箭头，当前有效性以 diagnostics 为准。

## 4. 模块、文件与关键函数

路径相对 src/：

| 文件 | 函数/阅读重点 |
|---|---|
| rov_control_core/include/rov_control_core/types.h | 状态、规划请求、限制、参考、进度的坐标/单位 |
| rov_control_core/include/rov_control_core/result.h | 先 ok()，成功后才 value()；失败含明确错误原因 |
| rov_control_core/src/planning/line_path.cpp | plan：端点→方向/长度；projectProgress：实际沿线与横向偏差 |
| rov_control_core/src/planning/quintic_trajectory.cpp | chooseDuration、create、sample、sampleHorizon |
| rov_control_ros/include/rov_control_ros/state_adapter.h | 适配接口、上一有效时间戳 |
| rov_control_ros/src/state_adapter.cpp | convert：frame→时间→有限值/四元数→速度旋转→提交历史；reset 清历史 |
| rov_control_ros/include/rov_control_ros/trajectory_preview_node.h | PreviewConfig、PreviewStatus、节点内部快照与 ROS 对象 |
| rov_control_ros/src/trajectory_preview_node.cpp | loadConfig、onOdometry、isStateFresh、createTrajectory、makePathMessage、onStart/onStop/onResetFault、onTimer、publishReference、publishDiagnostics、clearRun |
| rov_control_ros/src/preview_main.cpp | init→单线程 spin→shutdown |
| rov_control_ros/test/test_state_adapter.cpp | 坐标、坏数据、单调时间、拒绝输入不污染历史 |
| rov_control_ros/test/test_preview_math.cpp | 实际起点/朝向、端点/时间、越界、显示点数与时间溢出 |
| rov_bringup/launch/hippo_sim.launch | include 外部 Hippo 启动，只有一套 mixer |
| rov_bringup/launch/trajectory_preview.launch | 自研节点 + 可选 RViz，已有仿真时单独使用 |
| rov_bringup/launch/hippo_preview.launch | 组合上述两个入口 |
| rov_bringup/config/preview.yaml | 参考限制、消息时效、活动盒 |
| rov_bringup/rviz/trajectory_preview.rviz | map 下显示实际里程计、完整路径、参考姿态 |

源码用中文注释展开步骤；Allman 大括号、两空格、小驼峰和成员尾下划线。节点用单线程 executor，参数只在启动时读取，运行中修改会被明确拒绝。

## 5. 构建与测试

在 PowerShell 进入 WSL：`wsl -d Ubuntu-24.04`。以下均在 Ubuntu 终端执行：

~~~bash
cd /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control
source /opt/ros/jazzy/setup.bash
source ~/rov_sim/USTROV/ustrov_ws/install/local_setup.bash

MAKEFLAGS="-j2" colcon build --base-paths src \
  --build-base build/batch_b --install-base install-b \
  --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo

ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST colcon test --base-paths src \
  --build-base build/batch_b --install-base install-b \
  --event-handlers console_direct+
colcon test-result --test-result-base build/batch_b --verbose
source install-b/local_setup.bash
~~~

B 阶段为 35 个 GTest、3 个 CTest 入口（38 项）。C1 新增测试及最终结果见 §9。C1 的 ROS 接口测试会发布人工 /clock 和状态，因此上述测试命令单独使用 ROS_DOMAIN_ID=83，与默认域中的用户仿真隔离；不要在真实设备所在的域运行这些人工消息测试。

单独查看数学例子，不需要启动 Gazebo：

~~~bash
./build/batch_b/rov_control_core/test_path_trajectory \
  --gtest_filter=Trajectory.ExamplePrintsIndependentlyCheckedQuarterPoints
~~~

L=0.2 m、vmax=0.08 m/s、amax=0.1 m/s²，得 T=4.6875 s：

| t [s] | s [m] | v [m/s] | a [m/s²] |
|---:|---:|---:|---:|
| 0 | 0 | 0 | 0 |
| 1.171875 | 0.020703125 | 0.045 | 0.0512 |
| 2.343750 | 0.1 | 0.08 | 0 |
| 3.515625 | 0.179296875 | 0.045 | −0.0512 |
| 4.687500 | 0.2 | 0 | 0 |

仍可独立编译数学核心：`cmake -S src/rov_control_core -B build/core-new -DROV_CORE_WITH_AMENT=OFF`，然后 `cmake --build build/core-new -j2`、`ctest --test-dir build/core-new --output-on-failure`。

## 6. 只读预览的启动与使用（到点控制见 §10）

### 每个新终端先加载三层环境

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/rov_sim/USTROV/ustrov_ws/install/local_setup.bash
source /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control/install-b/local_setup.bash
~~~

对应 ROS 1 的系统 ROS → 依赖工作区 → 自己的工作区。原 .bashrc 中若仍 source 旧 ROV_Control 路径，应替换为上面的新路径；使用 `[ -f 路径 ] && source 路径` 可避免尚未构建时每次开终端报错。本次没有自动改写 .bashrc。

### 终端 1：启动一套仿真

~~~bash
ros2 launch rov_bringup hippo_preview.launch \
  vehicle_name:=uuv00 start_gui:=true start_rviz:=true
~~~

若 Hippo 已经运行，只用：

~~~bash
ros2 launch rov_bringup trajectory_preview.launch vehicle_name:=uuv00
~~~

等待终端出现 `READY：状态有效，可调用 start 预览`。不需要 roscore。自有 XML 使用 exec/namespace、$(find-pkg-share ...)、$(var ...)；外部 Python launch 由 include 复用。

### 终端 2：触发和观察

~~~bash
ros2 service call /uuv00/trajectory_preview/start std_srvs/srv/Trigger "{}"
ros2 topic echo /uuv00/trajectory_preview/diagnostics --once
~~~

RViz 中绿色是整条参考路径，参考箭头沿线移动；Actual Odometry 显示真实仿真状态。节点不会驱动机器人，所以此时实际 Hippo 不会主动追随参考。

~~~bash
# 停止预览
ros2 service call /uuv00/trajectory_preview/stop std_srvs/srv/Trigger "{}"

# FAULT 时先恢复状态来源，再复位；等待 READY 后重新 start
ros2 service call /uuv00/trajectory_preview/reset_fault std_srvs/srv/Trigger "{}"
~~~

参数修改：编辑 preview.yaml 后重建 rov_bringup 并重启；或传 `config_file:=/绝对路径/preview.yaml` 加载自己的文件。命名空间更换时设 `vehicle_name:=uuv_b`，服务和话题前缀随之改变，body_frame 由 launch 同步设置。

### 终端 3：记录数据（可选）

~~~bash
cd /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control
mkdir -p log
ros2 bag record -o "log/preview_$(date +%Y%m%d_%H%M%S)" \
  /clock /uuv00/odometry \
  /uuv00/trajectory_preview/planned_path \
  /uuv00/trajectory_preview/reference_pose \
  /uuv00/trajectory_preview/diagnostics
~~~

记录终端 Ctrl+C 正常结束，再 `ros2 bag info log/对应目录` 查看。完整仿真退出用启动终端 Ctrl+C；stop 服务只停止参考。

## 7. B 批预览验证结果与边界（2026-10-02）

- 三个包在 WSL Jazzy 编译通过；35 个 C++ 单元测试全部通过。三个 XML 入口被实际解析并运行。
- uuv00 下实际启动 Gazebo GUI、RViz、状态桥和唯一 mixer；RViz OpenGL 初始化成功，订阅话题和 Path 的 transient-local QoS 已核对。未把 GUI 进程启动等同于人工逐项检查画面。
- 实际参考起点约 (1.3,1.0,-0.107835) m，终点约 (1.3,1.2,-0.107835) m；101 个显示点，T=4.6875 s。实际 z 与 spawn 的 -0.5 不同，是模型被动上浮后的反馈。
- 约 0.6 s 暂停：参考时间/位置冻结；超过 2 s 无有效消息：FAULT；恢复仿真后仍锁存故障，reset_fault 后才能再次 start。
- 改名 uuv_b 后同样通过参考、暂停、故障/复位、停止清空 Path 验证；注入错误 frame 触发 FAULT。实际 ROS 图确认预览节点仅发布显示/诊断及 ROS 基础话题，无执行器发布端点；RViz 的三条业务订阅已随命名空间改变。
- rosbag 已保存并读取元信息：log/preview_b_renamed，4831 条消息，其中 Odometry 311、Path 8、参考 Pose 411、诊断 17、clock 4084。日志为预览验收数据，其中含专门注入的错误消息，不能拿来训练或评价控制性能。临时 C++ 验收客户端已清理，结果保留在 log/batch_b_renamed_probe.txt。
- 实际 Gazebo 时间重置触发了时间倒退 FAULT；但同次上游仿真报告部分 link/joint 不存在、Hippo 状态流未恢复。**这条“重置世界后只复位节点便继续”的路径没有通过；当前应退出整套 launch 再启动。** 普通暂停/恢复与 reset_fault 路径可正常使用。
- 改名实例退出时，上游 bridge 曾以 -11 退出，vehicle_spawner 删除模型超时后退出；本次自研预览节点正常退出，测试进程均已结束。这是上游关闭路径的待查问题，本批未修改 USTROV 或宣称其退出流程完全通过。
- 本批不证明运动学参考满足推力能力、闭环稳定性、视觉定位或真机安全。世界活动盒只约束参考中心点；pool.xacro 没有池壁碰撞体。
- 本次验收使用独立 ROS_DOMAIN_ID=84、GZ_PARTITION=rov_preview_batch_b；日常运行无需设置它们。如自行设置，所有终端必须一致。

此后新增的 C1 执行通路核验见 §9；已完成的水平到点控制见 §10。

## 8. WSLg 窗口空白 / WARN:COPY MODE 排查

2026-10-02 用户报告：Gazebo/RViz 只出现在 Windows 任务栏，预览空白，标题含 WARN:COPY MODE；ROS 日志已 READY，RViz 已完成 OpenGL 初始化。现场检查确认 Linux 端窗口已创建，但 /mnt/wslg/weston.log 中有 rdp_allocate_shared_memory 的 Input/output error，use_gfxredir=0；Windows RDPClient 日志也有 0x80070490 图形解码错误。

COPY MODE 表示 WSLg 退回通过 RDP 复制像素的显示方式；它本身不证明 OpenGL 或显卡驱动失效。[微软 WSLg 维护者说明](https://github.com/microsoft/wslg/discussions/312)。本机系统发行版的 /mnt/shared_memory 已存在并挂载为 virtiofs，错误出现在共享内存分配阶段。

恢复步骤（会结束全部 WSL 任务，先保存 Linux 中的工作）：

1. 启动仿真的终端 Ctrl+C，等待退出。
2. 在 Windows PowerShell 执行 `wsl --shutdown`，然后 `wsl -d Ubuntu-24.04`。
3. 重新执行 §6 的三条 source 和 hippo_preview.launch。
4. 核对两个窗口确实可见、可交互；仅进程存活或 READY 不算 GUI 验收通过。

本次经用户明确批准已执行重启；新 Weston 日志 use_gfxredir=1，未再出现此前的共享内存分配失败，新会话观察期内未见对应解码错误。GUI 是否实际可见仍需结合用户屏幕反馈确认。重启前日志保存在 log/wslg_before_restart.log，新仿真日志在 log/gui_recovery/。

启动日志里的 `Stereo is NOT SUPPORTED` 是立体显示能力提示；当前预览不发布推力/力矩，mixer 的输入超时置零是预期行为。它们不能解释本次 Windows 窗口传输故障。

## 9. C1：有限输入试验的代码、数据流和使用

本节对应用户 2026-10-03 确认的 C1。它检查执行通路、正反方向、死区和停止行为；新的闭环到点入口见 §10。原 trajectory_preview 始终保持只读职责。

### 9.1 文件与函数

| 文件 | 职责及关键函数 |
|---|---|
| rov_control_ros/include/rov_control_ros/hippo_command.h | HippoEffortCommand、ProbeConfig、ProbeTiming、ActuatorMessagePair 及接口；effort 无量纲 |
| rov_control_ros/src/hippo_command.cpp | validateProbeConfig 校验配置；samplePulse 计算有限梯形脉冲；checkProbeState 校验时序/空间/相对运动；makeActuatorMessages 完整填写两类消息；probeDuration/probeChannelName 为小型辅助函数 |
| rov_control_ros/include/rov_control_ros/actuation_probe_node.h | 节点函数和状态快照、初态、时钟、命令缓存、有限零补发截止时间 |
| rov_control_ros/src/actuation_probe_node.cpp | loadConfig→建立 ROS 对象；onOdometry/onThrusterCommand 接收状态与 mixer 输出；onStart 开始一次试验；onTimer 周期检查/采样/发送；stopOutput 归零；onStop/onResetFault；publishDiagnostics |
| rov_control_ros/src/probe_main.cpp | 单线程 executor；捕获正常 SIGINT/SIGTERM，ROS context 关闭前请求归零并继续有界 spin；强杀不保证退出处理执行 |
| rov_control_ros/test/test_hippo_command.cpp | 7 个公式、消息、坐标和非法输入测试 |
| rov_control_ros/test/test_actuation_probe.cpp | 8 个真实 ROS 接口测试，使用 C++ 假 mixer；不包含 Gazebo 动力学 |
| rov_bringup/config/actuation_probe.yaml | 参数/单位和候选值；默认 amplitude=0；实测后 hold_s 从0.3缩为0.1，保护阈值不放宽 |
| rov_bringup/launch/actuation_probe.launch | 仅起 probe，接已经运行的 Hippo |
| rov_bringup/launch/hippo_actuation_probe.launch | 组合 Hippo 与 probe，一套 Gazebo/mixer |
| rov_control_ros/CMakeLists.txt、package.xml | 增加 actuation_support、actuation_probe_node、测试及 ustrov_control_msgs 依赖；未引入姿态库 |

函数具体输入/输出、内部状态和边界见 [总体设计 §11](docs/PATH_TRACKING_DESIGN.md)。checkCommandSources 检查发布者数量/名称，makeTiming 统一时钟检查量，checkCurrentState 在 start 时进一步检查初始速度和倾斜。

### 9.2 一次运行的数据流

```text
YAML/launch → loadConfig → ProbeConfig（运行中固定）
odometry → StateAdapter::convert → latestState_ + steady 接收时刻
start 服务 → 校验状态/时钟/唯一命令源 → startState_、t0_、run_id
wall timer → checkProbeState → samplePulse(now_ros-t0)
  → publishCommand → makeActuatorMessages
  → thrust_setpoint / torque_setpoint → 上游 mixer → thruster_command
  → Gazebo → 新 odometry
各阶段/配置/状态年龄/发送值/mixer值/退出原因 → diagnostics → rosbag
```

全零基线1 s，上升0.1 s、保持0.1 s、下降0.1 s，零输入观察1 s，共2.3 ROS秒。完成后再有限补发零命令0.5现实秒。只有用户 start 才产生试验输出，launch 不自动 start。

状态机 WAIT_STATE→READY→RUNNING→FINISHED；错误进入 FAULT，恢复需要显式 reset_fault 后重新等状态和 start。FINISHED 表示输入序列结束，零命令不意味着物体因惯性/浮力产生的运动立即消失。

两类 setpoint 每次完整填写，ignore_x/y/z=false、未用轴为零。它们分两次发送，存在中间组合；全零基线确认后才进入脉冲。thruster_command 是 mixer 发送的电机命令，不是测得的推力。当前单轴幅值<=0.65，因此运行中还检查有效四路电机幅值<=0.1625及后四路为零。所有检查仅针对当前 Hippo 配置。

### 9.3 构建和测试：每条命令的含义

在 Ubuntu 终端执行；PowerShell 用户先 `wsl -d Ubuntu-24.04`，表示进入这个 WSL 发行版。

~~~bash
cd /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control
source /opt/ros/jazzy/setup.bash
source ~/rov_sim/USTROV/ustrov_ws/install/local_setup.bash

MAKEFLAGS="-j2" colcon build --base-paths src \
  --build-base build/batch_b --install-base install-b \
  --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo

ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  colcon test --base-paths src \
  --build-base build/batch_b --install-base install-b \
  --event-handlers console_direct+

colcon test-result --test-result-base build/batch_b --verbose
source install-b/local_setup.bash
~~~

| 命令/参数 | 含义 |
|---|---|
| cd ... | 切到唯一源码工作区；/mnt/c 对应 Windows C盘 |
| 第一条 source | 加载系统 ROS 2 Jazzy |
| 第二条 source | 叠加已经构建的 USTROV 仿真/消息依赖 |
| MAKEFLAGS="-j2" | 限制本次 Make 编译并行任务数为2，降低峰值内存 |
| colcon build | 按依赖顺序构建 ROS 包，对应 ROS1 工作区构建工具的职责 |
| --base-paths src | 只从自己的 src 查包，避免误扫外部工程 |
| --build-base / --install-base | 分别指定构建产物和安装目录；沿用 batch_b/install-b 不需要另搬源码 |
| --executor sequential | 包之间顺序构建；包内部仍可按 -j2 编译 |
| --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo | 向 CMake 传递“优化并保留调试符号”的构建类型 |
| ROS_DOMAIN_ID=83 ... colcon test | 只对本条测试命令使用域83，隔离测试的人工时钟/状态 |
| ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST | 本条测试只自动发现本机 ROS 参与者 |
| --event-handlers console_direct+ | 在终端直接显示测试程序输出 |
| colcon test-result ... --verbose | 读取测试报告并列出失败详情，不能仅凭构建成功代替它 |
| 最后一条 source | 将新安装的 ROV_Control 包加入当前终端环境 |

每个用于运行/服务/记录的新终端需 source 系统 ROS、USTROV 和 install-b 三层环境。这里的命令前置环境变量只作用于该条命令；不需要为了普通仿真全局 export 域83。

### 9.4 启动、开始、停止和更换通道

**终端1：已有 Hippo 正在运行时使用：**

~~~bash
ros2 launch rov_bringup actuation_probe.launch \
  vehicle_name:=uuv00 channel:=surge amplitude:=0.0
~~~

如果尚未启动 Hippo，则用组合入口替代上面一条，二者不要一起启动：

~~~bash
ros2 launch rov_bringup hippo_actuation_probe.launch \
  vehicle_name:=uuv00 start_gui:=true channel:=surge amplitude:=0.0
~~~

`ros2 launch` 是启动工具；`rov_bringup` 是包名；后面是 XML 启动文件。`vehicle_name` 决定话题/服务前缀并同步 body_frame；`start_gui` 控制 Gazebo 窗口；`channel` 指定单轴；`amplitude` 为命令域幅值，0用于首次通路检查。反斜杠只表示命令换行，后面不要跟空格。

**终端2：等待 READY 后开始一次试验：**

~~~bash
ros2 service call /uuv00/actuation_probe/start std_srvs/srv/Trigger "{}"
ros2 topic echo /uuv00/actuation_probe/diagnostics --once
~~~

第一条向 start 服务发送空请求，服务类型为 Trigger，`{}` 表示没有请求字段；响应 success 只表示试验获准开始。第二条打印一条诊断后退出；看 state、reason/message、amplitude、observed_max_ros_step_s 和发送值。

~~~bash
ros2 service call /uuv00/actuation_probe/stop std_srvs/srv/Trigger "{}"
ros2 service call /uuv00/actuation_probe/reset_fault std_srvs/srv/Trigger "{}"
~~~

stop 中断本节点试验并归零；FAULT 时 stop 不解除故障。恢复状态来源后，等归零补发结束再 reset_fault；复位只重新等待状态，不自动开始。正常完成的 FINISHED 可再次 start，但仍会重新检查起始速度/姿态。

更换参数时，先在终端1 Ctrl+C 退出本节点，再修改幅值重启；channel 可选 surge/roll/pitch/yaw。先用 `amplitude:=0.4` 核对死区；surge/roll/pitch 的已完成短脉冲幅值为 ±0.6，yaw 使用 ±0.55（±0.6 会触发转角保护，见 §9.6）。参数启动后固定，运行中 ros2 param set 会被拒绝。改 YAML 后重建 rov_bringup，或用 `config_file:=/绝对路径/文件.yaml`；channel/amplitude 的 launch 参数覆盖 YAML 中同名项。

### 9.5 记录原始数据

另开已加载三层环境的终端，在 start 前执行：

~~~bash
cd /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control
mkdir -p log
ros2 bag record -o "log/probe_$(date +%Y%m%d_%H%M%S)" --topics \
  /clock /uuv00/odometry \
  /uuv00/thrust_setpoint /uuv00/torque_setpoint \
  /uuv00/thruster_command /uuv00/actuation_probe/diagnostics
~~~

`mkdir -p` 确保日志目录存在；`ros2 bag record` 订阅并存储消息；`-o` 指定新的输出目录；`$(date ...)` 把当前时间写入目录名避免覆盖；`--topics` 后列出本次要保存的话题。日志终端 Ctrl+C 会正常关闭记录并写索引。然后运行 `ros2 bag info log/实际目录名` 查看消息数量和话题类型。

launch 自带屏幕日志只记录主要阶段；rosbag 保存输入/输出数值，二者职责不同。若只是看 motion 是否变化，可额外执行 `ros2 topic echo /uuv00/odometry --once`，但单个样本不能代替整个时间序列。

### 9.6 本批实际验证结果与限制（2026-10-03）

**构建与接口测试：**三个包在 WSL/Jazzy 构建成功；原35个GTest加本批7个计算/消息测试、8个ROS接口测试，共50个GTest通过。`colcon test-result` 将5个CTest入口也统计进去，显示55项、0失败。两个新XML入口成功解析，独立probe入口已经实际运行。接口测试使用C++假mixer，覆盖显式start、有限结束、stop、暂停/复位不重启、状态中断、错误frame、时间倒退、第二命令源和非法mixer时间戳。测试与真实Gazebo结果应分开理解。

**实际模型试验：**沿用固定USTROV版本和默认Hippo模型；查询实际mixer参数并保存在下述日志。使用独立 `ROS_DOMAIN_ID=84`、`GZ_PARTITION=rov_c1_20261003_01`、实例 `c1test`，未关闭用户已有 `uuv00` GUI仿真。以下保持段均为当前默认0.1 s：

| 试验 | 实际观测 | 状态/结论 |
|---|---|---|
| 零输入 | 两类setpoint与电机输出均零 | 初轮FINISHED，通路和零基线成立 |
| 各轴effort=0.4 | 电机峰值0.1；四台推进器报告推力峰值均0 | FINISHED；与源码死区推导一致 |
| surge ±0.6 | 沿初始机头速度峰值约±0.02480 m/s；观察窗口位移约±0.01198 m | FINISHED，前向正反一致 |
| roll ±0.6 | 脉冲初段机体x角速度均值约+0.0921 / -0.0608 rad/s | FINISHED，初始响应正反一致，随后存在回摆 |
| pitch ±0.6 | 脉冲初段机体y角速度均值约+0.0841 / -0.0112 rad/s | FINISHED，初始响应正反一致；初始状态不完全相同，不能拿这两个数比较对称性 |
| yaw ±0.55 | 机体z角速度峰值约+0.1133 / -0.1123 rad/s | FINISHED，正反一致；每台推进器推力峰值约0.045616 N |
| 手动stop | 非零脉冲期间调用服务，末次两类setpoint均零，节点回READY | 实际验证通过；物体仍可惯性运动 |
| 暂停Gazebo | 状态/时钟停止后进入FAULT；末次两类setpoint为零 | 实际验证通过；恢复仿真不自动start |

转动初段均值为验收客户端收到start响应后约1.10–1.14 ROS秒的样本，存在服务/采样偏移，只用于检查符号，不是惯量或增益辨识。各轴试验并非严格相同初态。effort=0.4时仍观测到小幅滚转等运动，不能把“推进器推力为零”写成“整个模型绝对静止”，其来源尚未单独辨识。这里的推力来自Gazebo插件独立输出 `/c1test/thruster_i/thrust`，临时桥接为Float64，区别于mixer的电机命令。

**保留的失败与修订：**

- 初始保持0.3 s、幅值±0.6的pitch/yaw触发0.50 rad/s角速度保护，故将默认保持改为0.1 s，原限制保留。
- 保持0.1 s时yaw ±0.6仍触发相对10°转角保护，归零后惯性仍导致转动；改用±0.55完成本批试验。动作更强不代表更适合辨识方向。
- 有几次出现ROS时间单次增量超限，其中一条诊断记录最大增量0.336 s；对应试验在非零输出前已FAULT并归零。保留0.10 s阈值，后续独立试验可以完成。尚未定位调度/通信延迟的根因，不宣称WSL具有硬实时性或每次运行必定通过。
- ROS CLI daemon曾返回过期图信息，直接使用 `ros2 topic info /clock --verbose --no-daemon --spin-time 2` 确认唯一时钟桥仍在运行。`--no-daemon`绕过缓存，`--spin-time 2`给直接发现2秒；这解决了查询结果歧义，不等于解释0.336 s增量。
- 本次独立实例已退出；关闭时上游Gazebo/spawner在SIGINT后超时，launch升级SIGTERM后结束。上游关闭顺序仍有待查项；用户原有uuv00 GUI启动进程保留。
- 图检查存在发现延迟，两条setpoint非原子发送；有限补发是尽力发送，不证明强杀、ROS context提前关闭或网络完全中断后仍可送达。20 ms是配置周期，未完成整个控制平台的实时性验收。

**记录位置：**`log/c1_validation_20261003_01/`（Git忽略）。每次都有独立 `node.log`、`observer.log`，失败目录未覆盖；`mixer.yaml`保存实际参数。`bag`保存初轮输入/状态，`bag_forces`包含推力核验和0.336 s故障，`bag_yaw_final`包含最终yaw ±0.55及stop，已读取元信息和消息；最后一个bag共267986条消息、10类话题。`resume_*`轮次主要保留验收客户端摘要，并非所有轮次都有完整bag；部分外部观察订阅未收齐电机峰值，不把其0峰值当成实际没输出，须结合推力/状态和节点诊断。临时C++验收客户端已清理，正式回归测试和结果证据保留。

C1只证明当前模型下有限输入的通路、符号、部分非线性与停止逻辑。此后的水平闭环见 §10；仍没有MPC求解器、PX4 HIL、真实估计器或真机控制证据。

## 10. 水平 XY 到点：直接发布目标运行

### 10.1 本次完成什么

沿用原 Hippo 四推进器，可控制前向推力和三个力矩。水平目标通过“制动→转向→直线五次轨迹→纵向 PD/前馈＋LOS→姿态 PD→物理分配”执行；到点后继续抑制纵向漂移，偏离5cm重新接近。深度只监测，不生成独立升沉推力。没有地图或障碍搜索。

自研新增：core 的 `tracking/planar_tracker.h/.cpp`、`tracking/hippo_allocator.h/.cpp`；ROS 的 `point_tracking_node.h/.cpp`、`tracking_main.cpp`；两份 `.launch`、`point_tracking.yaml`、RViz配置和两份正式 C++ 测试。复用原路径/五次轨迹/进度投影、状态适配。文件、每个函数的输入输出和内部状态见 [总体设计 §6](docs/PATH_TRACKING_DESIGN.md)。没有修改 USTROV。

新的总入口绕过上游 normalized mixer，自己的 `HippoAllocator` 将 N/N·m 转换为四台电机命令。其几何和曲线专属于原 Hippo 仿真，不是用户真实 ROV 标定；不要将 `thruster_command` 再交给另一层 mixer。

### 10.2 坐标怎么理解

收到第一条有效状态时固定 `uuv00/home`：原点为当时位置，x 是当时机头水平朝向，y 向左，z 向上。转向后此坐标系不跟着转。`reset_fault` 保留原点，完整重启重新捕获；这相当于软件启动原点，不能声称真实上电瞬间已经记录。

例如默认起点约为 map 中 `(1.3,1.0,-0.5)`，初始yaw约90°。发布home目标 `(0.3,0.2,0)`，世界水平目标约为 `(1.1,1.3)`：向初始前方0.3m、左方0.2m。实际z会因正浮力改变。消息z必须填0，只表示本次不请求深度控制；非零z会被拒绝。

### 10.3 构建：在 WSL Ubuntu 终端执行

先在旧仿真的启动终端按 Ctrl+C，退出 `hippo_actuation_probe` / `hippo_preview`。每个场景只开一个总入口，避免重复世界、时钟和执行器源。

```bash
cd /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control
source /opt/ros/jazzy/setup.bash
source ~/rov_sim/USTROV/ustrov_ws/install/local_setup.bash
MAKEFLAGS="-j2" colcon build --base-paths src \
  --build-base build/batch_b --install-base install-b \
  --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install-b/local_setup.bash
```

含义：`cd`进入唯一源码；前两条source依次加载系统ROS和已构建USTROV；`--base-paths src`只发现本工程包；`-j2`限制单包编译并行数，`--executor sequential`令各包依次构建；build/install参数继续用既有产物目录；RelWithDebInfo保留调试信息并优化；最后source加载新安装包。它对应ROS1的catkin构建再source devel，但ROS2默认使用install。

其他终端运行前也加载：

```bash
source /opt/ros/jazzy/setup.bash
source ~/rov_sim/USTROV/ustrov_ws/install/local_setup.bash
source /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control/install-b/local_setup.bash
```

### 10.4 终端1：启动

```bash
ros2 launch rov_bringup hippo_point_tracking.launch \
  vehicle_name:=uuv00 start_gui:=true start_rviz:=true
```

`ros2 launch`启动描述文件；`rov_bringup`是包；`.launch`内部是XML；vehicle_name决定节点/话题命名空间及body/home frame；后两项开启Gazebo GUI和RViz。无图形测试可都设false，物理仿真和控制仍运行。新入口固定use_sim_time=true，不需额外传入。

等待日志显示home已固定、`READY`。此时没有任务，不会自动发推进器命令。RViz绿色为完整计划路径，蓝色为实际轨迹，橙色为当前参考，红色为目标；深度漂移会让三维画面中的实际/参考高度不同，水平误差看diagnostics。

### 10.5 终端2：发一个点

```bash
ros2 topic pub --once /uuv00/goal geometry_msgs/msg/PointStamped \
  "{header: {frame_id: 'uuv00/home'}, point: {x: 0.3, y: 0.2, z: 0.0}}"
```

`topic pub`发布消息；`--once`只发一次，不需要持续发送；`/uuv00/goal`为输入话题；`PointStamped`包含坐标和坐标系；x/y单位m。未填写stamp时为0，节点允许按当前状态接收CLI目标。发布成功只证明消息发出，是否接受和是否到达须看diagnostics。

返回启动原点：

```bash
ros2 topic pub --once /uuv00/goal geometry_msgs/msg/PointStamped \
  "{header: {frame_id: 'uuv00/home'}, point: {x: 0.0, y: 0.0, z: 0.0}}"
```

可在运动中发布新点：先制动、转向再规划。重复同一点不重置进度。越界、坏frame、非零z或非法数字会拒绝，原任务继续。活动盒用map坐标配置；当前用户YAML中心范围x=[0,4]、y=[0,5]、z=[-2,2]。它是人为规划范围，不等于水池碰撞边界。目标header.stamp不作任务过期检查；反馈Odometry仍检查时效。

### 10.6 查看、停止、故障恢复

```bash
ros2 topic echo /uuv00/point_tracking/diagnostics --once
ros2 topic echo /uuv00/odometry_home --once
ros2 topic echo /uuv00/thruster_command --once
```

第一条显示阶段/误差/力和力矩/电机命令/时序；第二条显示相对启动原点的实际位置；第三条查看发送的8槽命令，只有前4路使用。它不是实际推力测量；READY阶段没有新电机消息，echo可能等待。

判断到达：`state=HOLDING`，距离<0.025m且水平速度<0.015m/s持续0.75s。已在目标圈内的近静止新任务可以直接进入保持。TRACKING的rms/max误差只累计带时间参考与实际XY偏差；`compute_ms`仅计算核心更新、分配和发送，不是整个ROS周期耗时。

```bash
ros2 service call /uuv00/point_tracking/stop std_srvs/srv/Trigger "{}"
```

调用服务请求取消任务、立即归零，并补发0.5 wall秒后等待新点；服务响应不保证机体位置立即静止。停止服务不能解除故障。

```bash
ros2 service call /uuv00/point_tracking/reset_fault std_srvs/srv/Trigger "{}"
```

先处理诊断中的原因（例如恢复仿真、退出重复控制节点），等归零结束后复位；home保留，旧任务不恢复，READY后重新pub。Gazebo“暂停”超过0.35s会触发FAULT；“重置世界”建议Ctrl+C后重启整套launch。整套退出用终端1的Ctrl+C，正常信号退出会尽力归零；强杀不能保证，当前直接电机通路仅限仿真。

### 10.7 记录一次完整数据流

```bash
cd /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control
mkdir -p log
ros2 bag record -o "log/point_$(date +%Y%m%d_%H%M%S)" --include-unpublished-topics --topics \
  /clock /tf /tf_static /uuv00/goal /uuv00/odometry /uuv00/odometry_home \
  /uuv00/point_tracking/home /uuv00/point_tracking/accepted_goal \
  /uuv00/point_tracking/planned_path /uuv00/point_tracking/actual_path \
  /uuv00/point_tracking/reference_pose /uuv00/point_tracking/diagnostics \
  /uuv00/thruster_command
```

`mkdir -p`确保目录存在；`-o`指定新的时间戳目录，避免覆盖；`--topics`列出记录的话题。`--include-unpublished-topics`允许提前订阅只有订阅端、还没有发布者的goal（已核对本机Jazzy支持）。启动仿真和录制后，等显示已订阅goal再pub，避免一次性目标在发现话题期间漏录。完成后在录制终端Ctrl+C正常关闭；`ros2 bag info log/实际目录名`查看元信息。重放用于离线分析时与在线控制域隔离，不向运行控制器重放goal/clock。

### 10.8 实测、边界与清理

验收用隔离的ROS_DOMAIN_ID=85、GZ_PARTITION=rov_point_20261003、车辆名pointtest，与用户默认域分开。日常启动无需设置这两项；如果自定义，各相关终端必须一致。

首轮Gazebo在无外加水流、真值状态下完成：

| 目标（home XY，m） | 场景 | 最终水平误差 | TRACKING水平RMSE |
|---|---|---:|---:|
| (.3,0) | 前进 | .059 mm | .553 mm |
| (.3,.25) | 换向到侧方 | .156 mm | .611 mm |
| (-.1,.1) | 身后点 | .053 mm | .563 mm |
| (0,0) | 回启动原点 | .371 mm | .613 mm |
| (.2,-.1) | 运动中换目标 | .799 mm | .842 mm |

每个到点结果还由外部验收器确认保持约2 ROS秒。最大带时间参考误差约1.313mm，观测电机幅值峰值约.148403（上限.4），深度相对首次状态上浮约.393511m。小误差属于确定性模型/真值闭环，不能外推为水下定位精度或真机效果。首轮观察器在首个/clock到达前记录起始时间，因此第一项打印duration=80.968s不是真实任务用时；不使用该列评价第一段时长，原始记录保留。

非零z、越界、错误frame均被拒绝且原任务未被替换；stop归零；暂停导致锁存FAULT并归零，恢复/复位后等待新目标。当前没有障碍避让、长期横流、传感器噪声/融合、真实电机或Pi实测结论。

最终版本开启Gazebo GUI/RViz再次完成上述序列：最终水平误差依次为.099/.176/.093/.378/.815mm，跟踪RMSE依次为.373/.439/.325/.530/.769mm，最大参考误差.955mm，观测油门峰值.147577。修正时钟就绪后的首段用时10.392 ROS秒（含额外2秒保持观测）。GUI进程及RViz OpenGL初始化成功、显示话题订阅已核对；未以进程启动代替对Windows画面的人工检查。

三个包编译通过；60个GTest全部通过，colcon连同7个CTest入口汇总为67项、零失败。新增7个core用例和3个ROS接口用例。初轮ROS测试fixture初始化早于rclcpp::init导致3个用例失败，已修正初始化顺序并完整重测通过，失败日志保留。新XML入口的--show-args与实际启动均通过。

证据保存在被Git忽略的`log/point_validation/`：`bag_first`/`bag_final`、两份CSV和`results_first.txt`/`results_final.txt`；试验现象见本节；可再生的测试日志已于11-30清理。正式C++回归源码保留；一次性验收客户端、脚本及其专用编译目录已清理。没有新增重复阶段.md，现行函数设计已合并入总体设计。

两个bag均已读取元信息：首轮231299条、最终94745条，均为10类话题。最终bag因话题发现漏录首个goal，共9条目标消息；首轮10条。最终首段依据节点目标日志、诊断与CSV核对，不将该bag称为无遗漏记录；上述使用命令已补提前订阅选项。退出最终场景时，上游bridge再次出现-11、spawner删除模型超时；自研节点正常退出。与此前B阶段一样，这是上游退出路径问题，尚未修复，不影响本次运行阶段的目标验收结论。

上面的2026-10-03数据使用当时0.08m/s、0.06m/s²低速配置。当前用户已将YAML改为0.8m/s、0.6m/s²，不能把旧验收数据当作新配置的结果。

### 10.9 参数调节与检查职责（2026-10-06）

到点节点现在支持ROS参数服务更新。删除了validateConfig中0.2m/s、3N、0.1N·m试验上限；实际速度/角速度/倾斜/深度阈值来自配置。max_actual_speed_mps、max_angular_speed_radps、max_tilt_rad、max_depth_drift_m设置为0可关闭对应运动监测；mission_timeout_s=0可关闭任务超时。状态有效性、时间回退、执行器接口范围和显式停止继续处理。

源码改动需要按§10.3重新编译；单独改YAML可直接加载源文件，随后重启：

```bash
ros2 launch rov_bringup hippo_point_tracking.launch \
  vehicle_name:=uuv00 start_gui:=true start_rviz:=true \
  config_file:=/mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control/src/rov_bringup/config/point_tracking.yaml
```

`config_file`指定实际读取的文件，从而不依赖install目录中的配置副本。保存YAML不会自动改变正在运行的节点。

运行中显式更新、查看（ROS 1中类似dynamic_reconfigure，这里用ROS 2参数服务）：

```bash
ros2 param get /uuv00/point_tracking max_speed_mps
ros2 param set /uuv00/point_tracking max_actual_speed_mps 1.0
ros2 param set /uuv00/point_tracking max_speed_mps 0.8
ros2 param set /uuv00/point_tracking max_thruster_command 0.6
```

`get`查询已提交值，`set`提交一次修改。提高参考速度前先提高实际速度监测阈值（或明确设0关闭该项）。启动/更新日志打印生效值；冲突错误报告参数名和数值。参数服务不把新值写回YAML，需要持久化时另改配置文件。

| 参数种类 | 生效时刻 |
|---|---|
| 增益、前馈质量/阻尼、力/力矩和电机限幅、运行监测阈值 | 参数事务成功后的下一个控制周期 |
| 参考速度/加速度 | 下一次生成轨迹；当前段时间律保持连续，发布不同目标会制动后重规划 |
| world/body/home frame | 启动时固定，修改需重启；已有home不随调参重新建立 |

参数回调先检查候选副本，全部通过后才提交算法配置，拒绝的事务不改变运行值。电机业务限幅集中在HippoAllocator；发送端保留[-1,1]归一化接口检查。单帧坏/乱序反馈只丢弃，持续无有效反馈才超时。ROS图只检查实际输出话题多发布者，不依赖订阅者数量、其他话题或mixer名称。

当前max_force_N仍为1.5N。名义阻尼5.39N/(m/s)，实际0.8m/s时仅阻力前馈约4.31N；配置允许0.8不表示机器人能达到该速度。分配饱和与tracking误差应结合diagnostics观察。本次清理和逐函数职责见总体设计§6.1。

**本轮验证：**三个包构建通过；67个GTest用例通过，colcon含7个CTest入口汇总74项，零失败。覆盖高于旧数值的配置、错误参数名、原子更新回滚、动态限幅、当前轨迹保持、坏帧丢弃/持续超时、真正的电机多源冲突、stop和故障复位。`log/parameter_cleanup_20261006/`保存构建（含首次失败）、测试及仿真日志。

独立Gazebo使用ROS_DOMAIN_ID=87、GZ_PARTITION=rov_parameter_cleanup_20261006、paramtest实例；没有关闭用户已有仿真。加载源码YAML的vmax=0.8m/s、amax=0.6m/s²、Fx上限1.5N后，home目标(0.3,0.2)进入HOLDING；采样水平误差0.010674m、速度0.004822m/s，TRACKING参考误差RMSE为0.049486m。运行中将实际速度阈值改为0.5被明确拒绝，查询仍为1.0；电机限幅改0.6、参考速度改0.4成功。再发home原点进入HOLDING，采样误差0.010326m、速度0.004661m/s，TRACKING RMSE为0.049233m。上述是诊断采样值，不是长期稳态精度，也没有证明实际达到0.8m/s。

stop响应成功并返回READY。隔离场景退出后所有测试进程结束；上游spawner/SceneBroadcaster退出阶段仍有世界状态超时提示，自研节点正常退出。没有新增一次性C++/脚本文件；正式回归源码保留，日志被Git忽略。

## 11. 逐电机开环工具与项目拥有者的阅读导图（2026-10-07）

### 11.1 本批目标与范围

`MotorProbeNode`把预先指定的归一化指令变成有限单电机脉冲，复用USTROV桥完成模式切换、解锁和上锁。它用于核对接线、方向、死区及后续测力标定，不执行路径规划，也不做位置/速度闭环。

**交付边界：当前只有标定的激励端，没有测力传感器输入、稳态窗口统计、自动多幅值扫描或曲线拟合。默认保持0.5s用于短脉冲通路检查，不是已经验证足够的稳态测力时长。** 仅录制电机指令和PX4状态不能得到推力曲线。已有`HippoAllocator::forceFromThrottle()/throttleFromForce()`使用仿真模型，不能作为本机实测标定。

新增文件：`rov_control_ros/include/rov_control_ros/motor_probe_node.h`、`src/motor_probe_node.cpp`、`src/motor_probe_main.cpp`、正式测试`test/test_motor_probe.cpp`；`rov_bringup/config/motor_probe.yaml`与`launch/motor_probe.launch`。两个包的构建/依赖声明同步更新，USTROV源码不改。所有运行和测试代码为C++17；启动为XML .launch。

### 11.2 先记住三条数据链

~~~text
已有仿真闭环：
goal(home) + Odometry → PointTrackingNode
  → 路径/五次时间律/PlanarTracker → HippoAllocator → thruster_command → Gazebo

本批开环工具：
channel + amplitude + 时间 → MotorProbeNode → thruster_command
  → USTROV Px4ActuatorBridge → ActuatorMotors → DDS Agent → PX4 → ESC → 推进器
       ↑ arm/stop 服务         ↑ VehicleStatus / 桥输出观测

后续真机闭环（尚未完成）：
相机标签 + IMU + 压力 → 有效状态 → 跟踪控制器
  → 真机标定的分配/推力曲线 → 同一套PX4执行桥
~~~

第二条链读取PX4状态只是判断是否允许输出，不根据运动误差修正u(t)，因此仍是开环。三条链运行时只能有一个thruster_command来源。namespace管理名称；不会自动转换单位、坐标、时间，也不会把仿真模型变成真实模型。

### 11.3 数据结构、单位与状态归属

| 量/状态 | 含义与拥有者 |
|---|---|
| `MotorProbeConfig` | 节点启动快照：channel 0..7、无量纲amplitude、ramp_s/hold_s秒、输出Hz、等待/输出超时秒 |
| `ActuatorControls.control[8]` | 自研节点发出的输入向量，无量纲[-1,1]。不是N/RPM/PWM微秒，没有世界/机体空间坐标含义 |
| `ActuatorMotors.control[12]` | 外部桥映射后的PX4逻辑Motor1..12；前8槽由桥填入，未用尾槽NaN。物理插口由PX4输出功能配置决定 |
| `VehicleStatus` | PX4报告的模式、Armed、failsafe快照；低频快照不能作为50Hz心跳。当前桥与probe均缓存它，失联行为仍须在实际固件上验收 |
| `MotorProbePhase` | 本节点IDLE/ARMING/RUNNING/STOPPING/FINISHED/FAULT，不等于桥的内部状态枚举，更不等于电机转速状态 |
| `lastOutputTime_` | 最近桥输出的steady接收时间，用于检测桥输出中断；接收到命令输出不代表ESC或电机执行成功 |
| `runId_` / `phaseStart_` | 第几次显式试验、当前阶段起点；start增加编号，进入RUNNING才开始脉冲计时 |

`motor_input_indices[m]`决定PX4逻辑电机m读取哪个输入槽，`motor_signs[m]`再乘正负号。默认映射来自USTROV，不是当前四电机的标定。`reversible_flags`不替代电调可逆模式或PWM中位设置。

原C1的surge/roll等effort经过四路混控；本工具直接给单电机输入。两者数值处于不同接口层，不能把仿真C1测得的0.526等阈值套给真实电机。

### 11.4 谁调用函数、谁改内存

程序只有一个业务`SingleThreadedExecutor`，`main`反复`spin_some()`；订阅、服务、定时器回调串行运行。ROS中间件可能有通信线程，但它们不直接执行我们所有业务函数；业务成员的修改集中在下面的回调中，当前不需要给这些成员加互斥锁。

| 触发事件 | 函数 | 改动/输出 |
|---|---|---|
| 创建节点 | 构造函数→`loadConfig()` | 参数一次校验，建立pub/sub/client/service/wall timer；启动为IDLE，幅值默认0 |
| PX4状态到达 | `onPx4Status()` | 更新模式/解锁/failsafe缓存及到达时间 |
| 桥电机数组到达 | `onBridgeOutput()` | 更新输出流时间、帧序号及全NaN标志 |
| 用户start | `onStart()` | 检查唯一命令源/桥/已上锁，清本次结果、增加runId、异步调用bridge arm，进入ARMING |
| 解锁服务返回 | `onArmReply()` | 只记“桥接受请求”；拒绝则停止。这里不开始脉冲 |
| 约20ms wall tick | `onTimer()` | 检查动态条件，满足Armed/Offboard和新鲜桥输出后进入RUNNING；计算elapsed，调用`makeCommand()`并发布 |
| 用户stop/时间到/异常 | `beginStop()`→`requestBridgeStop()` | 归零，异步调用bridge stop，进入STOPPING；无确认就继续等待/重试，不宣称完成 |
| 命令封装 | `publishCommand()` | 给8维数组加ROS发送时间戳，发布并缓存最后一次指令 |
| 阶段变化/约5Hz | `publishDiagnostics()` | 发阶段、终止原因、runId、输入、时序和PX4状态；rosbag负责存盘 |
| Ctrl+C/SIGTERM | `prepareShutdown()` | 运行中先停止；main最多再处理2s，未确认则报错退出。进程强杀依赖桥/PX4看门狗 |

定时器不是一条额外控制线程：executor到时执行回调。节点的50Hz与桥的50Hz是两个独立调度节拍，没有严格相位同步，不承诺硬实时。脉冲时间和超时使用steady_clock；ROS时间戳用于录包关联。`dt`由相邻tick的steady时间差得到用于间隔检查，波形直接按`elapsed = steady_now - running_start`求值，不累计假定的0.02s。

同一节点在FINISHED允许新的显式start；FAULT需确认PX4上锁、处理原因后重启，不能靠再次start解除。重启清空节点缓存和runId；不改变PX4硬件状态。节点不会因为重连而自动重放脉冲。

### 11.5 波形及一个完整例子

设输入通道2、幅值0.05、ramp_s=0.5、hold_s=0.5：总时长T=1.5s。

~~~text
相对RUNNING起点   0s      0.25s      0.5s      1.0s      1.25s      1.5s
control[2]        0       0.025      0.05      0.05       0.025       0
其他输入槽        0         0          0         0           0         0
~~~

这只是指令例子，不是已确认适合真机的幅值。按当前默认映射，control[2]进入PX4逻辑Motor3；对应哪个推进器必须查实际输出配置。停止时先发零，再由桥发全NaN并请求Disarm。FINISHED表示软件观察到stop接受、其后的全NaN输出和PX4已上锁状态，不能作为桨叶已完全静止的测量。

### 11.6 构建：本机已准备的WSL工作区

下列命令针对本机；每个新终端先加载环境。硬件工具采用显式CMake选项，原仿真构建默认仍关闭它。

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/rov_sim/USTROV/ustrov_ws/install/local_setup.bash
cd /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control
source install-motor-deps/local_setup.bash

MAKEFLAGS="-j2" colcon --log-base log/motor_build build \
  --base-paths src \
  --build-base build/motor --install-base install-motor \
  --symlink-install --executor sequential \
  --packages-select rov_control_core rov_control_ros rov_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DROV_BUILD_PX4_MOTOR_PROBE=ON -DBUILD_TESTING=ON

source install-motor/local_setup.bash
~~~

- 前两次source加载系统ROS及已有USTROV消息依赖；第三次加载本次硬件依赖。
- `install-motor-deps`包含USTROV固定的px4_msgs提交`392e831c1f659429ca83902e66820d7094591410`和未修改的ustrov_core；编译源在被忽略的`log/motor_probe_deps`及外部USTROV目录。
- `--build-base/--install-base`隔离本批构建产物，保持原`install-b`仿真环境可用；`MAKEFLAGS=-j2`和sequential限制编译并行度。
- `ROV_BUILD_PX4_MOTOR_PROBE=ON`显式加入硬件节点与测试；OFF时保留原仿真目标。
- `source install-motor/local_setup.bash`把本次可执行程序、XML/YAML放进ROS搜索环境。后续终端也需加载同样的三层依赖和此overlay。

在树莓派部署时，按USTROV的underlay说明初始化其px4_msgs子模块、构建underlay和`ustrov_core`，再在Pi上编译ROV_Control并启用同一选项。不能复制WSL的x86可执行文件到ARM64；本机固定消息版本仅用于源码兼容测试，不证明与设备固件匹配。

### 11.7 先在软件隔离环境运行验证

~~~bash
ROS_DOMAIN_ID=124 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
colcon --log-base log/motor_test test \
  --build-base build/motor --install-base install-motor \
  --packages-select rov_control_ros \
  --ctest-args -R '^motor_probe$' --output-on-failure

colcon test-result --test-result-base build/motor/rov_control_ros/test_results --verbose
~~~

`-R`只运行本批正式C++集成测试；测试自动创建模拟PX4节点和真实USTROV桥子进程，结束后清理。域124和LOCALHOST避免混入真实控制域；测试程序也检查这两个变量。没有启动Agent、访问串口或仿真水动力。当前运行结果记录在本节末尾，不能把软件模拟PX4称为已经接上真机。

### 11.8 真机使用步骤与命令含义

前置项：实际PX4固件与px4_msgs匹配；Agent连接实际串口/波特率；四电机对应的输出功能、可逆ESC/中位已确认。这里不猜串口和电调参数，不修改上游看门狗。第一轮在推进器动力断开的条件下验链，再安排水中固定台架试验。

终端1，已加载上面的环境后：

~~~bash
ros2 launch rov_bringup motor_probe.launch \
  vehicle_name:=uuv00 channel:=0 amplitude:=0.0
~~~

启动probe和已有bridge，不自动启动Agent、不解锁。`channel`为输入槽下标，`amplitude=0`表示完整走流程但输入始终为零。已有同一桥时加`start_bridge:=false`；不得同时运行core.launch.py里的mixer、仿真控制器或另一个thruster_command发布者。

若DDS前缀或状态话题不同，按实际话题传入`px4_topic_prefix:=... vehicle_status_topic:=...`。`vehicle_name`只控制ROS节点/相对服务的命名空间，不会自动改PX4客户端前缀。真实通道/符号用`bridge_config_file:=实际配置绝对路径`传入，配置可放自研bringup中，不能把原8路配置直接当标定。

终端2，观察当前阶段：

~~~bash
ros2 topic echo /uuv00/motor_probe/diagnostics --once
~~~

显示phase、graph_ok、PX4状态、命令值和终止原因。`graph_ok=true`只证明发现的命令源/桥关系符合要求，尚不证明物理接线正确。

录制证据（另开终端，按实际DDS前缀修改话题）：

~~~bash
mkdir -p log
ros2 bag record -o "log/motor_probe_$(date +%Y%m%d_%H%M%S)" --topics \
  /uuv00/thruster_command /uuv00/motor_probe/diagnostics \
  /fmu/in/actuator_motors /fmu/in/offboard_control_mode \
  /fmu/in/vehicle_command /fmu/out/vehicle_status_v1
~~~

录制“想发什么”“桥实际发什么”“飞控报告什么”；不把其中任何一条当作推力测量。等录包订阅成功后再开始一次试验：

~~~bash
ros2 service call /uuv00/motor_probe/start std_srvs/srv/Trigger '{}'
~~~

返回success表示试验请求已接受。观察ARMING→RUNNING→STOPPING→FINISHED；先确认全零试验，再依据台架条件选择非零幅值。修改通道/幅值时先等上锁，Ctrl+C结束launch，再用新launch参数启动；不能在运行中改参数。

随时主动停止本次试验：

~~~bash
ros2 service call /uuv00/motor_probe/stop std_srvs/srv/Trigger '{}'
~~~

这个服务由probe记录终止原因并调用桥stop；等待确认后结束。直接调用`/uuv00/px4_actuator_bridge/stop`也能停止原桥，probe会发现模式/输出变化并退出脉冲。软件服务不替代现场断电手段。

### 11.9 项目拥有者应能解释和检查的内容

无需记住所有源码，至少能沿以下问题定位到负责模块：

| 你要回答的问题 | 到哪里看 |
|---|---|
| 当前运行的是参考预览、仿真闭环，还是单电机工具？ | launch中有哪些node；不要只看进程名称“控制” |
| 目标/状态/输入分别是什么单位？ | 消息定义和config注释；位置m、力N、归一化电机输入是三层不同量 |
| 这次谁生成非零电机指令？ | 本批makeCommand；闭环时tracker+allocator。ROS图应只有一个最终命令发布者 |
| 谁允许指令到达PX4？ | probe观察条件；USTROV桥的PRESTREAM/Offboard/Arm状态机；PX4自己的输出许可 |
| 某个参数改了，何时生效？ | probe参数为启动只读；原point_tracking部分参数可在线事务更新，二者不能混用 |
| 某条消息出现，能证明什么？ | publish不保证执行；arm服务success不保证Armed；ActuatorMotors不是机械反馈 |
| 程序停止、定位丢失、桥消失各由谁处理？ | 当前probe/bridge退出链；未来定位健康需在真机闭环入口实现，本批不订阅定位 |
| 验证覆盖到哪里？ | 本批到ROS/PX4协议模拟；PWM、电调、电机方向、推力、Pi时序仍需实机验证 |

与Codex协作时，每批按“输入输出契约→函数调用图→修改清单→可复现证据→尚未验证的部分”审阅。要能用一个数值例子跟踪从参数到最终数组的变化，再看代码的边界分支；不要仅凭编译成功或终端READY判断整机已具备能力。

### 11.10 本批验证记录

2026-10-07：三个自研包及固定版本px4_msgs/原USTROV桥编译通过。新增12个GTest通过，包含波形正负/边界/全零、只发选中通道、解锁服务接受但PX4未解锁、预流/运行中停止、failsafe、启动前/运行中多命令源、发布节点消失、桥消失不能假报完成、非法配置及64位通道编号截断拒绝。原67个用例回归通过，合计79个GTest，colcon含8个CTest入口汇总87项，零失败/跳过。

真实桥保持默认1200ms预流和300ms命令看门狗；发布节点消失的本次软件观测为0.311935569s后收到Disarm。模拟PX4按VehicleCommand修改状态并广播，不运行PX4固件、不模拟电调/水动力；不能据此承诺真机最坏上锁延迟。域125/local的XML入口启动两个节点、默认零幅值/无解锁，SIGINT后二者正常退出；测试与烟测进程已结束。

首次构建在Windows挂载路径出现小于1s的Make文件时间偏差提示；px4_msgs增量构建复核成功，全部实际运行测试通过。自研代码的ROS整数转换警告已修复，随后增量colcon编译没有stderr。构建/测试原始日志保存在`log/motor_deps_build/`、`log/motor_build/`、`log/motor_test/`；XML烟测在`log/motor_launch_smoke.log`，正式测试结果在`build/motor/*/test_results/`。只保留一份正式C++测试源码，未生成一次性测试源文件。

仍未验证：树莓派ARM64构建/时序、实际PX4消息版本与预检、Agent/串口断链、PWM插口/电调中位/方向、推力曲线和视觉定位。桥发布的ActuatorMotors回读不等于飞控接收确认；实际断串口后的失联处置必须在所用固件上核验。

### 11.11 可选：从单电机脉冲到真机推力标定

**2026-10-07优先级更正：完整逐台测力不作为当前MPC学习或首个真机闭环的前置条件。** 用户指出复杂测力超出当前起步需要，当前必做路线改为§11.12。以下保留为需要准确物理推力分配或解释模型参数时的参考；不要求先购买测力设备。运动响应辨识可以建立控制模型，但不能冒充逐台牛顿级推力标定。

目标是逐台测量正、反向静态推力`F_i = f_i(u_i, V)`，再建立控制所用的逆映射`u_i = f_i^{-1}(F_i, V)`。这里“逆映射”表示由牛顿反查指令，与推进器反向旋转是两回事。死区不能唯一求逆，零推力指定零输入；正反分支分别处理，不假定对称，不外推未测范围。

实施顺序及每一步产出：

1. **查硬件和环境。** 收集QGC固件名称/版本、Pi系统/CPU架构/ROS、Pi与Pixhawk的USB或TELEM连接、实际设备路径与波特率、推进器/ESC型号、供电、各MAIN/AUX插口及输出功能、可逆/中位/上下限/上锁输出。Pixhawk 6C不是固件名称；若是ArduSub，当前PX4 DDS桥不能直接使用。测力设备型号、量程、分辨率及采集接口也要确认。Pi上原生构建，不能复制WSL的x86安装产物。
2. **断推进器动力，验通信及输出。** Agent和PX4客户端必须配对，消息定义与固件匹配；改topic名不能修复消息布局。按实际话题查看VehicleStatus，再执行§11.8的零幅值试验。核对解锁/上锁时的真实PWM或相应输出；不能用软件数组替代接口测量。当前自研probe和原mixer不得同时运行。
3. **单推进器水中固定，验通道/方向/停止。** 其余电调动力断开；以确认过的小幅值逐个测试。记录`输入channel→桥映射→PX4 Motor功能→物理插口→推进器→正输入推力方向`。这里核对的是推进器受力方向，不能只记录桨叶旋转方向。
4. **建立测力台。** 单推进器沿推力轴与拉压传感器连接，通过传感器向固定架传递受测方向的力，不能让其他刚性固定件绕过传感器分担该力。导线留松弛，支架不遮挡进出水流；若用杠杆，按力臂比换算。传感器先校准，再在最终浸水安装状态去皮；传感器/采集器无防水能力时置于水外。内净长1.35m、宽0.65m的水缸（2026-10-19用户更正，水深待测）先用于小幅测试，改变离壁位置并检查回流影响；不据尺寸直接承诺全量程静水标定。
5. **测配对数据。** 当前工具可以逐次更换幅值、显式start，配合外部测力仪人工记录。参数启动只读，换幅值/时间需结束并重启；同设置FINISHED后可再次start。保持时间由实测稳定过程决定，选已稳定且未受明显回流影响的窗口，不能平均整个缓升/缓降脉冲。每个幅值至少做3次起步复测，回零并等待水流平息；分别记录正反向、启动/退出死区、带载电压。窗口内持续漂移时不标为稳态点。
6. **形成可验证映射。** 保存`trial_id, thruster_id, channel, input_u, mapped_px4_u, voltage_V, force_mean_N, force_std_N, steady_window, mapping_revision`，有条件加电流、PWM实测和原始时序。每台的正反分支先用单调查表/分段插值，另选未参与建表的点验收。当前没有实现采集驱动、自动拟合或向控制器加载真实曲线；这些需在测力设备接口确定后按函数设计单独实现。

第一轮可以用数显推拉力计手工保存稳态读数，不必等自动测力节点才能开始。若只有相机、IMU、深度计，没有测力装置，只能验证执行通路；自由航行时存在惯性/阻力/耦合，不能直接用位移或加速度冒充单推进器推力标定。

工程参考：[PX4 ROS 2消息兼容说明](https://docs.px4.io/main/en/ros2/user_guide)、[DDS串口与Agent](https://docs.px4.io/main/en/middleware/uxrce_dds)、[执行器输出与可逆配置](https://docs.px4.io/main/en/config/actuators)、[Blue Robotics推力台](https://bluerobotics.com/thruster-test-stand/)。读取了上述相关正文；这些是接口/实验装置参考，未验证用户设备，也不照搬参考产品的PWM范围或推力参数。

### 11.12 当前主线：电机可控、反馈可信、简单闭环、MPC（2026-10-07）

目标是Pi 4B + Pixhawk 6C上获得可以解释、复现和改进的控制闭环。内净长1.35m、宽0.65m水缸的首个位置任务为沿长轴、基本固定航向的短程前进/后退，深度与横向偏离先监测；距离按净空、定位误差和停止距离实测确定。现有仿真任意XY到点不能直接接真机，原PlanarTracker会转头朝向身后目标，HippoAllocator使用仿真N级曲线。

| 步骤 | 做什么/复用什么 | 完成标志与实现状态 |
|---|---|---|
| 1. 核实和部署硬件链 | 查固件/ROS/接线/电调/输出配置，在Pi原生编译并接DDS；复用USTROV桥 | 收到真实PX4状态；知道物理插口对应哪个逻辑电机。10-12已实读Pi环境、underlay及已构建USTROV桥；ROV_Control部署与真实飞控握手待验收，见§11.13 |
| 2. 逐台水中短脉冲 | 复用MotorProbe，断动力验链后固定推进器测通道/方向/零点/大致启动死区/停止 | 四台各有映射记录。只验证可控输入范围，不要求牛顿数据；工具已实现，硬件未验证 |
| 3. 只读状态核验 | 复用IMU/压力桥；手动转动、已知浸深变化；核查采样时间/单位/有效性 | 角速度方向和数量级正确，压力来源确为外部水压计。IMU桥orientation无效，不能据四元数默认值控制航向 |
| 4. 首个小闭环 | 在确认有偏航控制能力且浮力/姿态和转角净空允许时，先做小幅机体z角速度PI控制，输出无量纲偏航指令 | 跟踪小参考、回零无持续自激，正常/失效停止可重复；这是待设计的新节点，r=0不等于保持绝对航向 |
| 5. 机载视觉与低速状态 | 下视相机、固定标签；现成C++标定工具+标签几何，先无动力手动验证；再形成可信位置/航向/速度 | 已知位移方向尺度可复现、延迟可测、丢标明确失效。无需先做完整VIO；自研定位/适配仍待实现 |
| 6. 短程位置PD基线 | 固定航向、有符号纵向参考；位置/速度误差输出无量纲纵向指令，与航向控制组合成整组电机命令 | 小幅前进、停止和不掉头后退可重复；横向/深度超范围终止。该真机入口尚未实现，不能调用旧XY入口代替 |
| 7. 局部运动模型 | 在相同经验混控、其他轴控制和限幅配置下，录实际发送电机指令及有效状态，拟合指令到运动的离散模型 | 用另一段记录验证多步预测；只覆盖测过的低速/电压/死区分支，不宣称恢复全部物理参数；待实现 |
| 8. 一维MPC替换 | 先手算预测与QP，再C++核心/数值闭环和现有仿真适配，Pi只算不发后替换纵向PD；其他已验证环和执行桥保持同一配置 | 同参考/限幅/初始条件对照PD与MPC，记录误差、饱和和求解耗时，异常时停止；MPC尚未实现 |

初期真机采用不同于Hippo物理分配的明确接口：`归一化纵向/偏航控制量 → 经通道/方向和小幅组合响应核验的经验混控 → 电机control[8]`。各电机的不一致、死区和饱和必须记录；不把几何矩阵乘无量纲命令称为精确N/N·m分配。若可获得厂家曲线可作带来源的初值；需要物理精度或粗模型限制控制时，再启用§11.11。

纵向教学模型可取`x=[s,v_s]`、无量纲控制量`c_s`，在固定工作范围辨识`x[k+1]=A*x[k]+B*c_s[k]+d`。`s`是home固定长轴上的位置(m)，`v_s`是该轴速度(m/s)。模型输入必须对应日志中实际使用的经验混控和限幅；死区/正反分支不保证一个线性模型通用。视觉速度需要带采样时间的滤波估计，不能直接将高噪声位置差分当作真值；USTROV EKF只在回放/时间/健康接口审核后考虑复用。

硬件接入等待时可继续手算MPC与C++数值课，不把相机或精确测力作为理解预测矩阵的前置条件。新增角速度、视觉、归一化控制/混控、硬件任务入口及MPC均先函数设计再确认实现；本节是实施路线，不代表代码已存在。

### 11.13 第一次SSH实读：Pi现有环境（2026-10-12）

本次通过SSH登录主机ustrov、用户pi（当时DHCP地址192.168.1.114）。Ubuntu 24.04.4 LTS、aarch64、ROS 2 Jazzy已安装并加载；MicroXRCEAgent位于/usr/local/bin，内存报告约7.6GiB，home所在分区约20GB可用。密码不写入文档或项目文件，DHCP地址可能改变。

已有/home/pi/USTROV，检查时HEAD=676c994且工作树干净；ustrov_underlay/install中有px4_msgs，ustrov_ws/install中有ustrov_core。初次查包只加载了系统ROS，因此Package not found；加载已有工作区后发现两个桥可执行文件：px4_actuator_bridge、px4_sensor_bridge。没有发现自研rov_control_ros包，此事实不代表后续已部署MotorProbe。

新SSH终端按现有路径加载：

~~~bash
source /opt/ros/jazzy/setup.bash
source /home/pi/USTROV/ustrov_underlay/install/local_setup.bash
source /home/pi/USTROV/ustrov_ws/install/local_setup.bash
ros2 pkg prefix ustrov_core
ros2 pkg executables ustrov_core
~~~

三层分别是系统ROS、PX4消息依赖、USTROV程序；source只影响当前终端。已确认这些安装产物存在，尚未核对其消息/桥版本与真实飞控是否兼容。

检查时没有Agent或硬件桥进程运行，ROS仅列出/parameter_events和/rosout。所查串口路径中发现/dev/ttyAMA5，没有USB串口结果；pi属于dialout组。ttyAMA5存在不证明Pixhawk接到了这个口，不能据此猜设备路径或波特率。

下一步所需信息为Pixhawk固件名称/版本，以及Pi到Pixhawk的接线（两端接口/引脚、实际波特率）。确认后再安排只读DDS数据接入与状态检查。本次没有安装软件、修改远端项目、启动Agent、请求解锁或运行电机；已经完成的是Pi环境和已安装包的核验。

### 11.14 自研仓库放到Pi：源码与构建产物分开（2026-10-12）

用户要求把Control_Sys_AUV放到树莓派，已从GitHub递归克隆到/home/pi/Control_Sys_AUV。主仓库提交d6bd13dda28933090efddffd84758889ea18d07d与电脑一致，USTROV固定为b1208e50becb9f74d4d0dcd8637ac11e73d3672a，嵌套px4_msgs固定为392e831c1f659429ca83902e66820d7094591410。电脑上的未提交文档修改及被忽略的本地AGENTS.md另行同步；不复制x86构建/安装产物或log。

复现源码下载的命令（目录已经存在时不要再次执行clone）：

~~~bash
git clone --recurse-submodules https://github.com/wanttobedone/Control_Sys_AUV.git /home/pi/Control_Sys_AUV
cd /home/pi/Control_Sys_AUV/ROV_Control
~~~

--recurse-submodules把两层外部依赖取到仓库指定提交；clone得到源代码，不等于ROS包已安装。后续在Pi原生构建，使用这套固定源码规划依赖。此前/home/pi/USTROV及其已有安装仍保留，该旧副本HEAD=676c994；不能未经核验将其产物与新子模块不同版本混为同一套已验证环境。真实固件/串口/消息兼容仍待确认，本次复制没有启动飞控控制程序。

### 11.15 QGC固件摘要与下一步只读检查（2026-10-12）

用户截图显示固件版本1.16.0rc、Generic Octocopter + geometry（Octocopter +）、系统ID=1、自定义固件版本0.0.0。版本标签已知，完整构建哈希尚未知；自定义版本字段不能证明固件源代码未修改。八旋翼软件配置与当前四推进器须区分，逐电机测试前核对逻辑Motor与物理输出、双向模式，不能据此复制八路参数。

在QGroundControl的MAVLink Console分别执行以下只读命令，将输出发回：

~~~text
ver all
uxrce_dds_client status
~~~

ver all用于取得实际固件构建信息；status用于确认DDS客户端是否运行及其通信状态。这两条在飞控控制台执行，不是在Pi SSH终端执行。同时确认Pi到Pixhawk两端的物理接口/引脚和波特率，之后再配置Agent读取状态数据。

新仓库锁定的px4_msgs=392e831c在Pi clone输出中显示v1.16.2标签；固件摘要为1.16.0rc。不能仅按版本名判断消息兼容，需要核对定义/版本及实际收发；PX4 v1.16的[官方ROS 2指南](https://docs.px4.io/v1.16/en/ros2/user_guide)说明消息定义须匹配，存在差异时可评估翻译节点。[客户端配置说明](https://docs.px4.io/v1.16/en/middleware/uxrce_dds)说明PX4客户端和Pi Agent需要按实际通道配对。本轮只有截图和文档核查，未启动控制输出。

### 11.16 实际UART/DDS遥测验证与复现（2026-10-12）

终端位置要区分：用户的QGC在另一台电脑，经USB Type-C连接Pixhawk；其中MAVLink Console执行的是飞控NSH命令，例如ver all、param show、uxrce_dds_client status。以下终端A/B则是电脑SSH进入Pi后执行的Linux/ROS命令，Pi无需安装QGC，两条链可以同时使用。

用户ver all：HW arch=PX4_FMU_V6C、PX4 version=1.16.0 c0、git=38d67f5a937f380e36cdeb8f90884e20ab1b683f，NuttX11.0.0；Build datetime为Mar31 2026。飞控客户端已经使用serial但disconnected，照片端口为TELEM2。参数截图确认SER_TEL2_BAUD=921600、UXRCE_DDS_DOM_ID=0；UXRCE_DDS_CFG值未取得，不填猜测值。

Pi实读：/boot/firmware/config.txt已enable_uart=1并在pi4段dtoverlay=uart5；/dev/ttyAMA5对应serial@7e201a00，活设备树uart5_pins为GPIO12/13，CTS/RTS默认未启用，对应getty inactive。已安装Agent库文件版本2.4.3且当时未运行。无需先改boot配置；树莓派串口名和飞控UART外设编号不是同一个命名空间。

终端A（登录Pi后），运行Agent并保持终端：

~~~bash
source /opt/ros/jazzy/setup.bash
MicroXRCEAgent serial --dev /dev/ttyAMA5 -b 921600 -v 4
~~~

serial指定串口传输，--dev为Pi设备路径，-b必须与飞控波特率一致，-v4为日志级别。本次出现create_client/session established/participant created，并发现实际/fmu话题。只运行一个占用该串口的Agent；Ctrl+C停止当前Agent。验证后本次临时Agent已停止，由用户在自己的终端复现。

终端B（另开Pi SSH会话），加载已构建且确认同为392e831c的旧消息underlay，只读遥测：

~~~bash
source /opt/ros/jazzy/setup.bash
source /home/pi/USTROV/ustrov_underlay/install/local_setup.bash
export ROS_DOMAIN_ID=0
ros2 topic list -t
ros2 topic echo /fmu/out/vehicle_status_v1 --qos-reliability best_effort --once
ros2 topic echo /fmu/out/sensor_combined --qos-reliability best_effort --once
ros2 topic echo /fmu/out/sensor_baro --qos-reliability best_effort --once
~~~

这里复用的是同版本消息包，不是旧USTROV执行桥程序。域0匹配用户参数；best_effort匹配PX4数据QoS，--once读取一帧结束。本次实际读取结果：

| 消息/检查 | 实际值与边界 |
|---|---|
| VehicleStatus | arming_state=1(上锁)、failsafe=false、pre_flight_checks_pass=false、system_id=1；当前不能据通信成功直接做解锁试验，应先查实际预检原因 |
| SensorCombined | 收到gyro_rad及accelerometer_m_s2；原始PX4数据为rad/s、m/s²、FRD，未通过sensor_bridge转FLU，加速度包含重力，不是已估计水平位置 |
| SensorBaro | device_id=5142033(0x4e7611)、pressure=9943.0、temperature=21.85、error_count=2；按源消息单位为Pa/°C。编码对应MS5837，具体02BA/30BA版本、压力比例/零点和已知浸深响应尚待核验，不能直接称可靠深度 |
| ActuatorMotors ROS图 | 发布者0、订阅者1；本次只有Agent和读取工具，未运行执行桥、请求解锁或发送电机命令 |

<a id="pressure-ms5837"></a>

**2026-12-18 补核压力比例。** 旧设备号 `5142033` 按公开位域对应 MS5837 类、I²C2、地址 0x76，不能单靠它区分 30BA 和 02BA。[旧固件对应的公开驱动](https://github.com/PX4/PX4-Autopilot/blob/38d67f5a937f380e36cdeb8f90884e20ab1b683f/src/drivers/barometer/ms5837/MS5837.cpp#L334-L346)将计算结果直接发布，[八桨 v1.18 对应的公开驱动](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/src/drivers/barometer/ms5837/MS5837.cpp#L340-L346)在相同计算后乘 10 才发布。若旧件为 30BA 且使用旧版算法，9943 对应约 99,430 Pa，能解释台架读数。旧实装差异待查。[02BA 与 30BA 的计算不同](https://github.com/bluerobotics/BlueRobotics_MS5837_Library/blob/master/src/MS5837.cpp#L146-L212)，不得给两艇的 ROS 输入统一乘 10。先按[已知浸深核验](docs/PATH_TRACKING_DESIGN.md#auv2-pressure)排查量程和比例。

版本检查范围：对比公开38d67f5的versioned/VehicleStatus.msg与392e831c，当前发现差异是vehicle_type的ROTARY_WING/FIXED_WING/ROVER常量分别0/1/2和1/2/3；消息读取成功不等于全部类型/枚举已兼容。实际固件导出sensor_baro，而公开同提交的默认DDS YAML未列出它，因此构建配置可能有本地修改，不能仅凭hash推断完全等同公开源码。后续控制接入前需分别核接口，本批只完成遥测通路。

同日用户复现尚未成功：Agent仅显示running/logger setup而无session established，ROS域0下无/fmu话题。再次实读Pi仅一个Agent占用ttyAMA5，921600/8N1、无流控、getty inactive。此时先保持Agent运行，在另一台PC的QGC控制台读取当前uxrce_dds_client status；根因和恢复尚未验证，不把重新安装ROS/复制代码作为已经定位的修复。

后续status截图确认飞控客户端Running/disconnected、serial、timesync false，循环已258435次。下一步重建该客户端会话，飞控保持上锁，Pi Agent保持运行，在另一台PC的QGC MAVLink Console一条完成后再执行下一条：

~~~text
uxrce_dds_client stop
uxrce_dds_client start -t serial -d /dev/ttyS3 -b 921600
uxrce_dds_client status
~~~

/dev/ttyS3是公开同固件hash的FMUv6C default.px4board中CONFIG_BOARD_SERIAL_TEL2映射；/dev/ttyAMA5是Pi的UART5设备，两个路径分属两块板，不能互换。stop结束当前DDS客户端，start显式按TELEM2和已读波特率重新建立会话，status检查连接。启动参数格式已核对[官方v1.16模块说明](https://docs.px4.io/v1.16/en/modules/modules_system#uxrce_dds_client)。等待数秒，目标证据是客户端connected和Agent session established，再检查实际ROS话题；仅启动成功不足以验收。本次尚未由用户执行/回传结果，不将旧会话状态猜测写成根因，也不修改持久参数。

用户随后回传成功的SensorCombined读取，timestamp=1791793969632654、gyro_rad约(0.000269,-0.000857,-0.001615)、accel约(0.3586,-0.2751,-9.7325)m/s²。数据模约9.74，符合近静止时重力响应；clip字段均0，仅一帧不代表长期偏置和质量已验收。gyro_integral_dt=4556、accelerometer_integral_dt=4429的单位µs，是积分时间窗，不直接代表ROS话题或控制周期。恢复数据已确认，但具体重启操作输出未回传，因此根因仍不作确定结论。

### 11.17 Pi原生构建与ARM软件验证（2026-10-12）

Eigen3.4、GoogleTest1.14、tf2_ros、diagnostic_msgs已在Pi安装。复用同提交392e831c的已编译消息underlay，在新固定USTROV源码只构建两个必需包，未修改外部源码：

~~~bash
source /opt/ros/jazzy/setup.bash
source /home/pi/USTROV/ustrov_underlay/install/local_setup.bash
cd /home/pi/Control_Sys_AUV/USTROV/ustrov_ws
MAKEFLAGS="-j2" colcon --log-base log/pi_hardware_build build \
  --base-paths src --build-base build/pi_hardware \
  --install-base install-pi-hardware --symlink-install \
  --executor sequential --packages-up-to ustrov_core \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=OFF
~~~

实际结果2包完成，6min34s；安装至USTROV/ustrov_ws/install-pi-hardware。build/log已被子模块规则忽略，新增安装目录在该Pi的.git/modules/USTROV/info/exclude中局部忽略；不修改子模块的.gitignore或固定提交。

随后构建自研包和正式测试：

~~~bash
source /home/pi/Control_Sys_AUV/USTROV/ustrov_ws/install-pi-hardware/local_setup.bash
cd /home/pi/Control_Sys_AUV/ROV_Control
MAKEFLAGS="-j2" colcon --log-base log/pi_build build \
  --base-paths src --build-base build/pi_native --install-base install-pi \
  --symlink-install --executor sequential \
  --packages-select rov_control_core rov_control_ros rov_bringup \
  --event-handlers console_cohesion+ status- \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DROV_BUILD_PX4_MOTOR_PROBE=ON -DBUILD_TESTING=ON --no-warn-unused-cli
~~~

初次收到数学核心完成(1min17s)后网络中断，用户随后确认断电。重新登录核对启动时间17:05:38、无旧编译进程、原日志中断而无编译错误，再按上面命令增量续编；实际三个自研包全部完成，本次10min41s。未删除源码或已有产物，也未启动第二个并发构建。

每个新的Pi终端使用这四层环境：

~~~bash
source /opt/ros/jazzy/setup.bash
source /home/pi/USTROV/ustrov_underlay/install/local_setup.bash
source /home/pi/Control_Sys_AUV/USTROV/ustrov_ws/install-pi-hardware/local_setup.bash
source /home/pi/Control_Sys_AUV/ROV_Control/install-pi/local_setup.bash
~~~

依次加载系统ROS、已确认同392e831c的PX4消息、新固定版本USTROV硬件包、自研包。不要在这条链中额外source旧USTROV的ustrov_ws安装；电脑WSL的install-motor与Pi的install-pi不互相复制。终端A仅运行Agent时加载系统ROS即可；包含库/节点/消息的终端按需加载对应层。

实际验证：file -L确认motor_probe_node为ELF64 ARM aarch64；ros2 pkg prefix rov_control_ros定位到install-pi；ros2 launch rov_bringup motor_probe.launch --show-args成功列出参数（这是XML解析，不是实际节点启动）。数学核心两个CTest入口通过，共21个规划/10个跟踪分配用例；另执行MotorProbe的12个正式软件测试，约30.44s完成：

~~~bash
cd /home/pi/Control_Sys_AUV/ROV_Control
ROS_DOMAIN_ID=124 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
colcon --log-base log/pi_test test \
  --build-base build/pi_native --install-base install-pi \
  --packages-select rov_control_ros --executor sequential \
  --event-handlers console_cohesion+ status- \
  --ctest-args -R '^motor_probe$' --output-on-failure
colcon test-result --test-result-base build/pi_native --verbose
~~~

结果为43个GTest用例通过；colcon包含MotorProbe的CTest入口共44项，0错误/失败/跳过。数学核心通过直接ctest执行，故没有额外dashboard入口计数。没有重跑其他ROS测试，也未验证MPC/真实电机。隔离测试使用域124、本机、C++模拟PX4和新编译的真实桥，测试前缀为motor_test_PID，未启动Agent/访问串口；与真实DDS域0不同。非法参数用例重复创建同名临时节点会有rosout重复注册提示，测试仍通过，不是实际电机命令源冲突。

构建/测试日志在log/pi_build/、log/pi_test/及USTROV/ustrov_ws/log/pi_hardware_build/；正式结果在build/pi_native/*/test_results。最后检查无MotorProbe/测试桥/Agent进程，子模块工作树干净、主仓库只有同步文档修改。编译产物和日志忽略，正式C++测试源码保留。

当前允许下一步只读核查真实VehicleStatus/预检原因及电调输出映射；安装成功不代表已完成真机解锁、PWM/电调中位/正反方向、深度比例或闭环。实际电机试验在这些条件核验后单独安排，不直接加载Hippo仿真参数或发布任意XY目标。

<a id="rov-pwm-history"></a>

### 11.18 一体推进器、QGC输出映射与当前下一步（2026-10-12）

用户确认电调内置于推进器。供货图列正向31N、反向26N、7A/6S、PWM/DShot/DShot双向、PWM脉宽1～2ms；这些不是本机测力或协议验收。图中“4S～6S LIPO (7.4～22.2V)”不一致：普通LiPo的4S标称14.8V、6S标称22.2V，6S满充25.2V，需供货方确认实际允许满充电压；不据此更换电池。图中未给PWM停转中位、死区、初始化等待、允许频率、干转条件；不要仅凭1～2ms推定1500µs停转。DShot双向字样也不能代替对正反推力模式的确认。

**2026-12-22 补充。** 用户确认四桨艇与八桨 AUV2 使用同款内置电调推进器。四桨已完成手柄开环，下表保留当时的飞控配置。卖家回答「±50 以内」，未明确正反向起转脉宽或停转区间。两艇可共用同款推进器的测力方法和规格资料，逐桨接线、极性、中立点、死区和失信号行为仍须实测。

用户随后补充AUX页面，并说明四台推进器统一接电源控制板、PWM线束由飞控AUX引出。当前功能分配如下；它说明软件对应关系，不证明电源板内部信号透传或四台的实际针脚/机体位置：

| 物理输出 | 当前功能 | 默认桥映射下的probe输入 |
|---|---|---|
| AUX1 | Motor1 | channel0 → control[0] → Motor1 → AUX1 |
| AUX2 | Motor2 | channel1 → control[1] → Motor2 → AUX2 |
| AUX3 | Motor3 | channel2 → control[2] → Motor3 → AUX3 |
| AUX4 | Motor4 | channel3 → control[3] → Motor4 → AUX4 |
| AUX5～8 | Motor5～8 | 仍有软件功能分配，不证明有实装电机或完全未接线 |
| MAIN3、MAIN4 | Motor3、Motor4 | 同一逻辑功能也分配在MAIN，是否留空需按实际接线确认 |
| 其余MAIN | Disabled | 当前无已分配功能 |

MAIN/AUX各分组为PWM400Hz，显示Disarmed1500、Minimum1100、Maximum1900（单位µs）。400Hz是物理PWM帧率，桥/probe的50Hz是ROS命令发布率，两者职责不同。Rev Range(for Servos)是舵机范围反向，不是电机双向；左侧Direction CCW描述几何旋转方向，也不是运行中正反推力开关。[官方执行器配置](https://docs.px4.io/v1.16/en/config/actuators)的Bidirectional/Reversible才是几何中的双向电机选项；电调自身还须支持并启用对应模式。先确认接线，之后再清理确实未用的MAIN及AUX5～8功能；本轮未修改配置。

当前代码路径是MotorProbe::onStart请求现有桥解锁；PublishOffboardHeartbeat把position/velocity等设false、direct_actuator设true；PublishMotorOutput按motor_input_indices和motor_signs填ActuatorMotors并带reversible_flags=255。默认映射为0..7，但第5/8逻辑电机符号为-1；这源自外部配置，尚非本机标定。QGC左侧八旋翼几何由软件机架选择产生；本工具直接给逻辑电机输入，不用该八旋翼矩阵混控，物理输出功能分配仍必须正确。

QGC截图当前为Hold/Not Ready，报告无有效位置、全球位置、高度估计及无手动输入。依据[官方v1.16 Offboard控制层表](https://docs.px4.io/v1.16/en/flight_modes/offboard)，direct_actuator这一层不要求位置估计；不能把Hold页面直接当作MotorProbe解锁结论，也不能据此保证解锁成功。PX4仍负责模式/解锁检查，桥没有force-arm参数；onStart服务success仅表示已开始请求，RUNNING才表示其观察到Armed/Offboard和桥输出。高度报错不直接证明本项目压力驱动故障，仍须分开验收。

代码中的msg.direct_actuator=true是已实现的C++赋值，不能在QGC/NSH执行。用户误输入该行得到command not found，说明它未作为命令生效，无需为此改代码。参数截图尚未返回实际数值，不能认为已查出设置；截图第一项的名称似被写成空格。下面是实际控制台命令，不要输入nsh>提示符或分号，不一次粘贴多行。

在另一台电脑的QGC MAVLink Console保持飞控上锁，先粘贴这一行、按Enter、等待输出：

~~~text
param show COM_RC_IN_MODE
~~~

收到第一项的名称和值后，再粘贴这一行并按Enter：

~~~text
param show COM_ARM_WO_GPS
~~~

show只读取、不更改。第一项确认是否仍要求RC/Joystick；官方v1.16的4表示忽略手动杆输入，设为4会失去通过杆输入接管的用途，不能当成只消除提示的修改。第二项查询GPS检查策略；v1.16参数参考定义0拒绝/1警告/2禁用，不能照旧版本说明猜当前值。[参数参考](https://docs.px4.io/v1.16/en/advanced_config/parameter_reference#COM_RC_IN_MODE)

如果单条输入仍没有数值，可在QGC Parameters页面分别按完整参数名搜索、回传显示值。AUX截图已收到，剩余需要电源控制板PWM接口及接线近照、实际电池串数/电压、卖家确认的PWM中位/频率；据此确定单电机试验的channel及幅值。电池→电源板→内置电调是供电链；Pixhawk AUX→电源板信号接口/线束→内置电调是控制链，板上究竟如何转接待核。当前不提供start/解锁操作，不更改机架/输出/检查参数；没有运行电机或新增实现代码。下一批实验按确认中位→核对物理映射→短时低幅正反脉冲推进，完整测力仍不是起步前置。

## 12. AprilTag实物ID与旋转检查（2026-10-19，已有运行截图）

用户选择有桌面的Ubuntu电脑，USB相机直接连接该电脑。先用[AprilRobotics官方C++示例](https://github.com/AprilRobotics/apriltag/blob/master/example/opencv_demo.cc)清点标签、检查检测和旋转，本节不依赖ROS或内参；10-21另实现离线标定适配见§13.8。用户已提供多标签ID/边框截图和后续录像，尚无逐帧真实检测率/完整ID清点或米制精度结论。已有录像先离线筛选与标定检查，再做地图和只读位姿验证。

在这台Ubuntu电脑的桌面终端执行，首次安装工具：

~~~bash
sudo apt update
sudo apt install build-essential cmake git libopencv-dev v4l-utils
mkdir -p ~/vision_tools
git clone --depth 1 https://github.com/AprilRobotics/apriltag.git ~/vision_tools/apriltag
cmake -S ~/vision_tools/apriltag -B ~/vision_tools/apriltag/build \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=ON \
  -DBUILD_PYTHON_WRAPPER=OFF -DBUILD_TESTING=OFF
cmake --build ~/vision_tools/apriltag/build --target opencv_demo -j2
~~~

apt更新包索引并安装编译器/构建工具、OpenCV开发库和摄像头查询工具；mkdir创建独立工具目录，clone下载官方源码（已有该目录时直接复用并核版本，不重复clone）。cmake的-S/-B指定源码/构建目录，Release启用优化，BUILD_EXAMPLES启用示例、关闭Python包装和库测试；--target只构建opencv_demo，-j2控制并行编译任务数。不执行sudo make install，第三方工具源码和产物在个人工具目录，不写入USTROV或ROV_Control。

查询摄像头：

~~~bash
v4l2-ctl --list-devices
~~~

同一相机可能有多个video节点，选实际图像采集节点；以下以/dev/video0为例：

~~~bash
~/vision_tools/apriltag/build/opencv_demo -c 0 -f tag36h11 -x 1
~~~

- -c 0为相机索引；例如采集节点为/dev/video2时改-c 2。打开失败先核节点和是否被已有预览程序占用。
- -f tag36h11指定实物字典。
- -x 1表示检测不降采样，便于先观察细节，处理速度仍需实测。
- 示例用驱动默认图像模式，启动会打印宽高/FPS（不等于实测端到端频率）。清点ID可以先用默认模式，冻结布局前要在最终分辨率/裁切/曝光和湿光路复核。
- 弹窗内有彩色边框和数字ID；示例绿边为p0→p1、红边为p0→p3，可用红绿交点追踪同一个物理角。键盘焦点在图像窗口时按任意键退出。

检测步骤：逐张正对相机，记录ID并在背面或标签白边之外标记；每张面内旋转90°/180°/270°，正常解码时ID不变，参考边/角点随实体旋转。清点实际16张的ID、有无重复，并记录与包装范围的差异。再临时摆2×2，检查实际高度、倾角、两标签/四标签交接处的ID稳定性；先空气中测试，再最终水中复核。可静止观察约10s并旋转/移动作为人工初筛，正式检测率和最长丢检还需逐帧统计，不把人工预览当量化验收。

ID由图案编码，不需要印数字；当前地图一ID对应一个固定物理位置，排列顺序可以任意。图案也编码规范方向，检测器处理面内旋转；物理安装无强制朝上要求，但地图必须记录真实角点/朝向，不能只量中心再将全部旋转设为零。建议固定相机，选检测到的同一参考边朝同一缸边以便测量，或直接量每个有序角点的地图坐标。详细数据流与边界见总体设计§13.8。

## 13. 用现有AprilTag做水中相机标定与地图测量（2026-10-21修正）

用户明确现有16张AprilTag，无棋盘格；本节使用固定缸底标签，撤回10-20独立棋盘格路线。用户已确认检测黑框宽高均80mm，包装外100mm不作求解边长；真实ID集合仍需记录。已有多标签检测截图和用户水中录像，尚未得到真实K/D、地图或定位精度。10-21用户确认设计并授权实施：新增rov_localization离线C++适配工具，复用原生AprilTag与OpenCV，先自动选同一ID多视角；实际命令见§13.8。水缸内净1350×650mm，用户确认录像使用最终湿光路并有倾角/高度变化；视频尚未在本机处理，模型/精度仍待验收。

### 13.1 三份数据的职责

| 数据 | 产生方式 | 用途 |
|---|---|---|
| 相机模型、K、D、图像尺寸 | 最终光路中多视角拍摄已测量几何的AprilTag，调用标定求解器 | 把像素与成像方向联系起来；K焦距/主点单位px，D含义依模型 |
| ID与有序四角的map坐标 | 实测缸底标签尺寸/位置/方向 | 将识别ID对应到固定世界几何，坐标统一m |
| T_BC | 相机固定在ROV后测量/复核安装关系 | 将相机定位变成base_link定位；平移m、旋转为明确方向的矩阵/四元数 |

原始视频、实测标签几何和求解结果是实验数据；尚未生成任何正式标定YAML。后续输出包含模型/K/D/实际图像尺寸和误差，字段与ROS CameraInfo/配置须显式对应，不能只改后缀。

### 13.2 固定最终光路与图像模式

1. 正式数据使用实际水中光路：相机与标定图案之间的最终窗口/壳体/水层应与运行一致，不临时增加水缸侧壁玻璃。空气中先练习工具流程，正式参数单独用水中数据产生。IP66本身不能作为可浸水验收；如果另加壳体，带最终窗口一起标定。
2. 固定焦距、对焦、图像分辨率及裁切/缩放方式；关闭会改变几何的数字变焦/防抖，控制自动对焦（如设备有此功能）。曝光应让图案清楚且少拖影；只改曝光通常不改变K，但会改变可检测性。记录设备、模式、光路和OpenCV版本。
3. 退出占用相机的opencv_demo，再在该桌面Ubuntu终端查询。10-21用户实录确认本次/dev/video3可采图，后续插拔仍需核设备节点：

~~~bash
opencv_version
v4l2-ctl -d /dev/video3 --list-formats-ext
v4l2-ctl -d /dev/video3 --list-ctrls
~~~

opencv_version核库版本；formats核可用像素格式/尺寸/帧率；ctrls核曝光/对焦选项（没有的控制项不强设）。需要时安装采集工具/求解库：

~~~bash
sudo apt update
sudo apt install libopencv-dev ffmpeg
~~~

原opencv_interactive-calibration的棋盘格参数不适用于当前AprilTag录像，不再执行-t=chessboard或-w=9/-h=6。现有opencv_demo仍检查ID/角点；本项目离线标定工具已实现并通过软件测试，按§13.8构建运行。

### 13.3 先标相机内参，再测完整标签地图

不增加独立承载板，保持缸底标签平整、位置固定。用户10-21补充单格10mm，并进一步确认检测黑框外边宽高均80mm（0.080m），不包含外围白边；该实测尺寸可作当前单标签目标参数。内部编码格不是棋盘格内角点，不可据此把旧命令改为8×8/10mm继续使用。现有标签的浸水耐久性以实际材料/粘接验收为准。

内参与整缸地图分两步，不能把测完16张标签坐标作为所有内参标定方法的前置条件：

- **起步用单标签多视角。** 从录像选一个反复清晰出现的真实ID；只取这张标签的四个有序检测角点，以实测宽高构造其局部平面四角（m、Z=0）。相机移动、俯仰/横滚和改变距离，生成多组观测；无需先量该标签在缸底的位置、16张间距、水深或每帧相机姿态。画面允许出现其他标签，首版不把未知相对几何合并。每帧只有四点，约束与角点冗余较少，需检查视角/边缘覆盖和独立位移，不能将生成参数视为精度验收通过。
- **联合多标签时再量相对几何。** 同一帧的多张标签若作为一个目标共同求解，必须知道各ID在同一目标系中的有序角点；不能把每张标签都以自己的中心为原点后直接拼接。可以先测一小片标签，无需一次测全16张。完整缸底地图按§13.6另测，用于后续map定位。

标定的输入是已知几何点与多张图像中的对应像素，不限定为棋盘格。当前原生AprilTag检测输出可按ID/有序角点关联到实测几何，再交给OpenCV C++ calibrateCamera等求解器；不自己写非线性优化器。不同帧可以看到不同标签子集，只要对应关系正确、点分布和视角约束充分；不要求拍全16张，也不强制把它们重排成标准AprilGrid。

用于普通平面内参初始化的目标系取标签平面Z=0、长度统一m；单标签时可直接以该标签中心为原点。这不是运行map，也不改变map W的参考水面Z=0契约。运行角点仍用W中的z=-H；相机内参求解不要求先建立目标系与W的关系，米制map定位前再补齐地图。

### 13.4 录制原始标定视频

示例先选择设备明确支持的MJPG、1280×720、30fps；三者须由formats输出确认，否则按支持值替换。标定结果绑定实际图像模式，不能仅凭500万商品信息填写尺寸。创建新的数据目录，示例录像不覆盖已有数据：

~~~bash
mkdir -p ~/vision_data/calibration_wet_01
cd ~/vision_data/calibration_wet_01
ffmpeg -n -f v4l2 -input_format mjpeg -video_size 1280x720 \
  -framerate 30 -i /dev/video3 -c:v copy wet_01.mkv
~~~

- -n拒绝覆盖已有输出；第二次试验更换目录/文件名。
- -f v4l2选择Linux相机输入；input_format/video_size/framerate请求已确认的采集模式。
- -i是设备输入，-c:v copy将MJPEG直接装入视频容器，不额外有损编码；若设备只有YUYV，需另选适当采集/编码方案，不照抄此MJPG示例。
- 在FFmpeg终端按q结束并完成文件写入；可用ffplay wet_01.mkv回看清晰度。

10-21用户日志确认已录得wet_01.mkv：/dev/video3、MJPEG、1280×720、30fps、约2分13.5秒、约1.45GB；Ctrl+C后正常结束。用户确认最终水中光路及俯仰/横滚/高度变化。随后已在lab用0.1.1处理并生成候选XML，结果见§13.10；本机未读取原视频。保留现有录像，不因先前缺少XML直接重录。

标签固定在缸底，正式采集让相机在最终水中光路中移动和倾斜；保持镜头与窗口相对关系不变。采集约20～30个有差异的清晰姿态作为起步样本目标，不是算法最低数或精度承诺。每个姿态稳定约1～2s。单标签路线让选定ID完整进入中央和四周，并产生不同倾角/尺度；已测多标签路线可优先看到几张分布开的完整标签。不把单帧完整16张作为条件。

| 画面变化 | 实际操作 | 增加的约束 |
|---|---|---|
| 中央及四周 | 移动相机，让可用标签分别进入画面中央、四角/四边附近 | 覆盖不同成像位置，观察边缘畸变 |
| 不同距离 | 在可成像范围改变相机离标签平面距离，覆盖实际20～50cm计划区间；若将来在10cm运行则另验该高度 | 改变投影尺度，避免只适配一种距离 |
| 不同倾角 | 改变相机俯仰/横滚，例如约15～30°的中等倾斜，保持完整标签清晰 | 改变透视几何，改善内参估计可辨识性 |
| 独立复核姿态 | 另拍一段不同位置/距离的视频，不用于拟合 | 留作验收，避免只检查训练数据 |

不能只改变航向、只平行平移，或在同一姿态连拍几十帧。气泡、饱和反光、糊帧、严重透视压缩或无完整可解码标签的画面不用于拟合，现有有效样本不足时再补拍。联合已测多标签时不同帧的ID/角点数可以变化，实际配对由检测ID和实测目标几何确定。

### 13.5 离线求解并检查相机参数

现有opencv_demo只给出ID和四角，不会求K/D。10-21实现的calibrate_camera流程为：读原始录像→原生检测ID/有序四角→选一个样本充分的ID→用80mm宽高生成局部四角→筛选不同视角并留出时间组→调用OpenCV标定→子集焦距稳定性/法线/重投影/径向映射检查→输出候选参数/报告/选帧CSV。后续若增加联合多标签输入需另提供实测相对几何。没有重写解码器或非线性优化器。

文件/函数/状态/验证说明见PATH_TRACKING_DESIGN§13.10。独立rov_localization包支持无ROS的CMake和ament构建；原视频只读，新结果目录须尚不存在，防止覆盖。失败仍保存具体诊断但不写camera_wet.xml；成功参数也明确标为candidate_requires_metric_validation。已有录像先检查，不预设需要重拍。

复用边界补充：本地USTROV b1208e5有include外部visual_localization的入口，但没有该视觉包源码；fake_vision订阅真值Odometry，不能用于真实相机。Hippo上游已有视觉链与calibration.launch.py，但官方标定流程使用标准ROS棋盘格标定器。应优先复用Hippo/AprilTag/OpenCV，只增量补当前AprilTag录像适配；上面的新包目录是拟议组织方式，不是必须全部重写。K/D计算只需最小离线入口，无需等在线定位/滤波/控制完成；先检查已有录像，只有有效样本/覆盖不足才补拍。

用户旧命令未产生camera_wet.xml，不能把-of理解为无条件创建结果文件：该交互工具的-t=chessboard寻找9×6棋盘格内角点，不是AprilTag编码格。源码中缺少defaultConfig.xml会回退默认高级参数，非致命退出条件；保存函数仅在相机矩阵非空时写结果，正常结束还检查标定状态。现有日志不足以确定应用为何迅速退出，但目标类型不匹配已使该命令不适用；无需补造defaultConfig.xml或把按s当作解决方案。

普通平面针孔基线可调用cv::calibrateCamera，输入每帧在P中的实际角点与对应像素，初始化平面点Z=0；不使用尚未标定的K先算出“真值”几何来标定自己。若需fisheye等模型，按实际数据决定并调用匹配API，不能把不同模型D混用。K焦距/主点单位px，D依模型，目标长度m；每帧求得的相机/目标外参也不等同T_BC。

保存原始视频、实测标签几何、参数结果、相机模式和水中光路记录。检查校正后结构、图像边缘和留出数据；重投影误差不能直接证明厘米精度。若残差随位置/距离系统变化，先核测量、模式、目标平面与采样，再评估镜头模型/折射或有效工作范围。平面水界面非严格单一针孔，湿标定仍需独立位移验收。

### 13.6 建立固定水缸坐标与地图

1. 排干/降低水位便于测量，在标签之外标固定缸底内角P，X沿135cm长边、Y沿65cm短边，俯视为右手XY，Z向上。map W的XY与P对齐，Z零点沿用建图参考水面并在缸壁留固定标记；量该标记到标签表面的H。标签共面时z_W=-H，水面以后变化不重置地图，压力数据另转换。P不是机器人上电任务home。
2. 确定最终标签布局并固定。实测每张黑白交界检测边长（包装80mm仅作候选），中心位置、方向，或直接测四个检测角点；不要量100mm白边外角来替代黑框角点。使用钢尺/直角尺作垂直投影，所有坐标从同一参考量取，减少逐张累加误差；检查交叉距离、重复量取和标签平整度。
3. 对每个真实ID核有序四角：官方示例红绿边交点p0、绿边另一端p1、红边另一端p3、剩余点p2。保存顶视参考照片并记录该顺序对应哪些实际角；不能将图像左上角固定当p0。贴得与轴对齐时可由中心±半边长得到几何角点，再按实际方向排列；有斜转时按实测旋转或直接量角点。
4. 建议原始表先记毫米及参考标记：ID、边长、p0…p3的X/Y/表面高度、复测差值、照片索引；进入地图时统一m。ID与位置一一对应，未知/重复ID不补猜位置。H量到标签表面，不能以0.8m缸高代替。
5. 后续tank_tags.yaml使用每个ID的实际边长和有序P_W[4][3]；配置尚未生成，当前不要抄示例假坐标。初次一张/小片地图核轴向与尺度，再扩展全缸；标签移位/旋转后重测相应项。

### 13.7 验证地图、相机定位与机体安装关系

接入拟实现的只读定位工具后，以固定夹具/直尺导向让相机光心近似保持姿态，沿map X/Y移动已知50/100mm，在中心、边缘和标签交接处重复，记录估计位移偏差和静止散布。标定数据与验收位置分开；手持位移只查大致方向，不作毫米精度证据。图案共同旋转/定位翻转、跨ID跳变、位置随高度/画面位置系统漂移均需查明；当前opencv_demo只显示ID，不会自动输出这一步所需位置。

相机装回ROV并刚性固定后，按B=FLU、C=光学右/下/前测T_BC：光心相对机体原点的平移与三轴方向，方向通过已知姿态复核；内参标定中每帧板外参不是T_BC。PnP得到T_CW，再用T_WB=inverse(T_CW)*inverse(T_BC)得到base_link在map的位姿，T_AB始终表示B到A。最终链为图像+K/D+ID对应世界角点→相机map位姿→安装外参→机体map位姿；不提前给T_BC填单位阵。

软件工具与用户设备验收分开：离线C++工具已在本机WSL构建/测试；lab已处理真实录像并生成该相机的候选XML（§13.10），本机核对了XML/报告/CSV，未读取原视频。地图、安装外参和独立米制精度尚未验收。在线定位节点和XML launch仍待后续按复用缺口设计实施。

### 13.8 实际构建、运行与报告解读（2026-10-21）

**本批文件与职责。** src/rov_localization中vision_types.h定义像素/米/秒与观测数据；AprilTagDetector拥有原生family/detector并输出同一p0..p3顺序；CameraCalibrator负责扫描/选ID/选帧/求解/检查/保存；main只解析命令行并调用run；config/calibration_options.yaml保存80mm与实验选值；正式C++测试保留。没有新增相机ROS节点、滤波或执行器发布者，没有改USTROV。

**将源码放到lab电脑。** 此批尚未自动提交/推送，直接git pull不会带上未提交文件。可复制src/rov_localization目录，也可用当前交付的rov_localization_20261021_r2.tar.gz（工具0.1.1，不含构建/视频）；它替代旧r1包，修复帧数元数据误判。假设新包已复制到lab的~/Downloads，解压到新父目录以保留旧源码/构建：

~~~bash
mkdir -p ~/vision_tools/calibration_r2
tar --keep-old-files -xzf ~/Downloads/rov_localization_20261021_r2.tar.gz -C ~/vision_tools/calibration_r2
cd ~/vision_tools/calibration_r2/rov_localization
~~~

mkdir创建工具父目录；tar解压源码，--keep-old-files拒绝覆盖已有同名文件，若已有旧副本先换一个新父目录；cd进入带CMakeLists.txt的包根目录。已有~/vision_tools/apriltag不受影响。

**安装构建依赖并编译同一份C++，无需ROS：**

~~~bash
sudo apt update
sudo apt install -y build-essential cmake pkg-config libopencv-dev libapriltag-dev libgtest-dev
cmake -S . -B build -DROV_LOCALIZATION_WITH_AMENT=OFF -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j2
ctest --test-dir build --output-on-failure
~~~

- apt update刷新包索引，install安装编译器/CMake/依赖与正式测试库。
- cmake -S .读取当前源码，-B build将产物放build；WITH_AMENT=OFF取消ROS包装；BUILD_TESTING=ON构建测试；RelWithDebInfo保留调试信息并优化。
- cmake --build实际编译，-j2最多两个并行编译任务；ctest运行测试并只在失败时打印详情。
- Ubuntu24.04的AprilTag3.3.0包有错误CMake导出路径，本项目优先通过pkg-config链接同一已安装库；不修改系统文件。程序记录实际OpenCV/AprilTag版本。

**直接处理原录像，不重新采集：**

~~~bash
./build/calibrate_camera \
  --video="$HOME/vision_data/calibration_wet_01/wet_01.mkv" \
  --config="$PWD/config/calibration_options.yaml" \
  --output="$HOME/vision_data/calibration_wet_01/results_02"
~~~

--video指定已保存录像；--config读取尺寸/筛选/模型选值；--output指定尚不存在的新结果目录，其父目录须存在。$HOME为该Ubuntu用户家目录，$PWD为当前包目录。命令使用--参数=值，路径有空格也保留引号；反斜杠只续行，后面不加空格。示例results_02若已存在则改为results_03，保留上一结果。默认target_id=-1自动比较覆盖/尺度/数量；需手动指定时在同一命令末尾加--tag-id=实际ID。--help显示入口参数。

退出码0：本批图像检查通过，写camera_wet.xml、calibration_report.yaml、selected_views.csv。XML含pinhole、plumb_bob、3×3 camera_matrix、5项dist_coeffs、实际图像尺寸、ID/尺寸/来源/版本，尚不是ROS CameraInfo文件，不只改后缀直接装入驱动。退出码2：质量/采样/求解失败，报告具体原因，无相机XML；退出码1：输入参数/输出路径/写盘等入口错误，终端显示原因。

~~~bash
cat "$HOME/vision_data/calibration_wet_01/results_02/calibration_report.yaml"
head -n 8 "$HOME/vision_data/calibration_wet_01/results_02/selected_views.csv"
~~~

cat看报告；head看CSV表头和前7条。报告先看status/message、selected_id、fit_views/holdout_views、rms_px/holdout_rms_px、image_span_x/y、normal_spread_deg、focal_split_relative_change及tags/rejections。包络span不是均匀覆盖率，解码margin不是角点协方差；CSV的frame_index/time可定位原视频样本。无标签/模糊/完整性拒绝多先查成像，同ID视角不足再针对性补拍；不要只为生成XML盲目放宽选值。

**参数修改与验证边界。** 所有实验选值位于config/calibration_options.yaml，修改后重新运行、新建结果目录。首版仅pinhole，不自动断言商品镜头模型。OpenCV4.6标准差实现对每帧四点会产生NaN，本工具仍复用其K/D求解，改用两组视角各自重拟合的焦距相对变化检查，报告不是统计标准差/置信区间。时间由文件帧号/FPS构造，仅供抽样；真实曝光时间未知。留出按视频时间组分离，仍是同段视频的图像检查，不替代§13.7独立尺量位移/高度/边缘验收。

**已验证的软件范围。** 本机WSL Ubuntu24.04、GCC13.3、OpenCV4.6.0、AprilTag3.3.0，独立CMake构建及8项GTest通过（CTest一个汇总入口）。包括真实36h11图案四向旋转、已知K/D投影恢复、静止重复帧拒绝、无标签录像失败诊断、合成MJPEG录像→检测→选样→求解→XML/报告/CSV，以及原视频字节不变/拒绝覆盖。临时测试视频/结果由正式测试夹具清理，测试源码保留。初次构建暴露并修复AprilTag包导出路径/测试utils库链接问题；初次测试6通过2失败，定位OpenCV4.6标准差自由度实现后改成子集稳定性检查，最终8通过，失败日志保留在忽略的构建目录。0.1.1测试数和lab真实录像的后续结果分别见§13.9、§13.10；本机未读取原视频，独立米制精度仍未验收。

同一份源码已通过ROS2 Jazzy的colcon/ament构建安装，并验证source对应install后ros2 run rov_localization calibrate_camera --help可发现入口。该检查未启动ROS图像/定位或真机控制。桌面Ubuntu先按上述无ROS方式运行即可；本批是离线命令行程序，不需要launch。

### 13.9 首轮真实报告与0.1.1修复（2026-10-21）

用户在lab运行r1后提供calibration_report.yaml和仅表头的selected_views.csv：OpenCV4.6.0/AprilTag3.3.0，1280×720/30fps，实际解码4002帧、抽样667帧，容器报告4006帧，耗时约101.77s。旧工具因“实际帧数+1小于报告帧数”在扫描结束抛错；selected_id=-1、fit/holdout=0，NaN只是尚未求解，不是已算出的K/D失效。

这是工具检查依据错误：OpenCV FFmpeg get_total_frames在nb_frames缺失时会由duration×fps估算帧数，不能把非零CAP_PROP_FRAME_COUNT当精确总数。相差4帧（约0.1%）本身不足以判断录像损坏，也不足以证明完整无损。0.1.1删除该致命判断，保留frame_count_difference（实际减元数据）、frame_count_warning和eof_limit；有差异只提示并继续选样/求解。read=false仍不能区分EOF与解码错误，无图/分辨率变化/样本与质量门控仍有效。若需独立排查解码，在lab运行ffmpeg -v error -i wet_01.mkv -map 0:v:0 -f null -检查错误输出，单独保留结论。

首轮报告有候选ID16=153、1=105、0=102、9=101、10=82，不能把候选数当不同视角数；当时尚不知道这些ID的有效覆盖，因此先用0.1.1重跑原视频，不重新采集。首轮CSV仅表头，无法据其补算K/D；后续重跑已有完整60行CSV和候选XML，见§13.10。

修复涉及vision_types.h（诊断字段）、scanVideo/saveResult（差值告警/报告版本）、构建元信息0.1.1和正式测试。新增用例修改临时AVI元数据为19帧、保留15张真实图像，确认报告差值-4且能进入选样阶段，不再因该差异抛错；白图仍因没有标签失败，不写假XML。修复后9项GTest通过，原合成录像到XML路径回归通过；临时用例文件自动清理。真实录像未在本机读取；lab后续选样/求解结果见§13.10，独立精度尚未验收。初版8项测试记录保留在§13.8，当前版本测试数为9。

### 13.10 lab真实湿标定候选结果与下一步（2026-10-21）

本节依据用户提供的camera_wet.xml、calibration_report.yaml和完整selected_views.csv，三份输出已核对。工具0.1.1、OpenCV4.6.0、AprilTag3.3.0，lab处理约36.82s，4002解码/667抽样帧；原始录像未在本机读取。用户将该次实验配置max_holdout_rms_px从2.0改为2.3后重跑，XML与报告状态为candidate_requires_metric_validation。此为本次实验选值，仓库默认配置仍为2.0；不是算法误差降低或已完成独立定位验收。

| 检查量 | 实际结果 | 解释 |
|---|---|---|
| 标签与视角 | ID16；47拟合、13留出 | 只使用该ID的80×80mm已知局部几何；没有求出16张标签的地图 |
| 拟合RMS | 1.476898px（门槛1.5） | 用于求K/D的47个视角；接近本次门槛 |
| 留出RMS | 2.213650px（本次门槛2.3） | 固定K/D，估计13个留出视角外参后重投影；同段视频验证，不是独立米制真值 |
| 角点包络 | 横向0.958967、纵向0.957954 | 角点最小/最大包络约占图宽高95.9%/95.8%；不代表均匀覆盖该面积 |
| 法线最大夹角 | 56.18795° | 视角存在变化，不是相机安装俯仰标定值 |
| 两组焦距重拟合最大变化 | 6.5347%（门槛25%） | 相对全组fx/fy的变化，不是统计置信区间 |
| 其余图像检查 | 正焦距/图内主点、正深度、径向导数抽样检查通过 | 径向抽样不证明完整二维畸变映射可逆，也不替代水下系统误差验收 |

候选参数绑定1280×720原图和该湿光路。K单位px，D按plumb_bob的k1,k2,p1,p2,k3顺序、无量纲：

~~~text
K = [675.434437,   0.000000, 677.439238;
       0.000000, 671.130192, 349.137555;
       0.000000,   0.000000,   1.000000]
D = [0.746329310, -0.205327268, -0.018293589,
     0.066863663, -0.015357379]
~~~

fx/fy是像素焦距，不是镜头标称2.8mm；cx/cy是主点。D不能因为商品称“无畸变”而丢弃。原图+K/D交给PnP，或图像校正后使用匹配的K_rect和零畸变，不能对已校正图再次应用原D。更换裁切/输出模式/调焦/光路时重新核对；XML是OpenCV格式，尚不是可直接装入ROS驱动的CameraInfo YAML。

CSV独立重算留出RMS与报告一致。留出组中位数1.596191px，帧2634/87.8s为5.686647px，占该组平方误差总和50.7635%；其余显著样本含33.0s/2.852343px、120.8s/2.467809px。拟合组68.2s/5.084252px和39.8s/4.430897px也值得回看。残差本身不能确定是反光、运动成像、角点误差、平面姿态解或模型偏差；不据此自动删帧、换模型或要求重录，保留原始记录。

10-21当时安排先做固定标签局部系的只读位姿、重投影叠加与独立50/100mm位移/高度验收，再建立地图及T_BC。11-02用户确认并实施最小工具，见下节；11-03改为直接推进ROS原型接口（§13.14），静止/专门尺量不再前置；实际光路的绝对精度仍待验证。单个完整标签就能起步，内参可用于同一相机模式下其他ID，不需要每张重标相机；全缸坐标还需各ID在共同地图中的真实几何。标签平面歧义、边缘/高度相关偏差和跨ID一致性仍需验证。

### 13.11 单标签只读定位：录像与USB相机实验（2026-11-02）

**已完成什么。** 用户确认实施前一轮的最小定位范围，rov_localization更新至0.2.0。新增tag_pose_preview普通C++入口，直接复用已有AprilTagDetector与OpenCV，不要求ROS、全缸地图或T_BC。读取已得到的湿光路XML，从指定ID四角求相机在标签局部系中的位姿；支持原录像和桌面Ubuntu的V4L2 USB相机，显示原图/角点序号/坐标轴/候选位置姿态，记录每帧CSV。此处“实时”仅指读相机，不是ROS图像链或闭环控制。

**改动与函数链。** 新增tag_pose_estimator.h/.cpp、tag_pose_preview_main.cpp、config/tag_pose_options.yaml、test/test_tag_pose.cpp，更新CMakeLists/package.xml；旧标定求解与默认门槛保持原实现。详细接口/状态见总体设计§13.11，调用顺序为runPreview→loadCameraModel/loadTagPoseOptions→构造TagPoseEstimator/AprilTagDetector→VideoCapture::read→detect→estimate→writePoseRow/showPose。每帧独立，未滤波或补旧位姿。

estimate保持K/D固定，调用solvePnPGeneric(IPPE)取得两个平面解，分别solvePnPRefineLM，仅保留正深度且误差未增加的细化结果；按原图重投影误差选候选，两个明显不同姿态误差太接近时标ambiguous_pose。该检查是实验启发式，不保证排除所有平面翻转或水下系统偏差，需看真实静止/已知位移记录。

**坐标和单位。** L以固定ID标签中心为原点，X从p0指向p1，Y从p3指向p0，Z=X×Y；轴跟随标签编码，可看窗口的p0…p3和红X/绿Y/蓝Z。L不是水缸map、ENU/NED、机体或上电home。C为光学右/下/前。PnP输出T_CL，程序取R_LC=R_CL转置、p_LC=-R_LC*t_CL；界面位置和CSV候选x/y/z为相机光心在L中的坐标m。相机可能位于负Z侧，height_m=abs(z_L)是光心到标签平面的垂距，不等于斜视时的t_CL.z。RPY从R_LC按Rz(yaw)*Ry(pitch)*Rx(roll)展开，单位度，只是相机光学系姿态显示，不能当成ROV机体航向；完整R_LC也保存在CSV。

#### 13.11.1 在lab的Ubuntu电脑构建

交付包rov_localization_20261102.tar.gz只含本包源码/配置/正式测试，不含录像、build或伪造内参。复制到Ubuntu的~/Downloads。已有源码位于主仓库时可直接cd到ROV_Control/src/rov_localization，执行下方cmake部分。使用交付包时创建新的父目录，不覆盖旧r2源码：

~~~bash
mkdir -p ~/vision_tools/tag_pose_01
tar --keep-old-files -xzf ~/Downloads/rov_localization_20261102.tar.gz \
  -C ~/vision_tools/tag_pose_01
cd ~/vision_tools/tag_pose_01/rov_localization

cmake -S . -B build -DROV_LOCALIZATION_WITH_AMENT=OFF \
  -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j2
ctest --test-dir build --output-on-failure
~~~

mkdir创建目录；tar解压源码并拒绝覆盖已存在文件；cd进入包。沿用已安装的g++/cmake/pkg-config/libopencv-dev/libapriltag-dev/libgtest-dev，无需重装ROS。WITH_AMENT=OFF构建普通C++程序，BUILD_TESTING=ON启用正式测试，-j2限制编译并行。ctest应显示两个汇总入口通过，合计18个GTest；无需source工作区，也无需launch。

#### 13.11.2 先回放旧录像

下面假定内参保存在上次results_03，若实际目录不同，只替换--camera路径；输出目录每次换新名称，父目录~/vision_data已有：

~~~bash
./build/tag_pose_preview \
  --video="$HOME/vision_data/calibration_wet_01/wet_01.mkv" \
  --camera="$HOME/vision_data/calibration_wet_01/results_03/camera_wet.xml" \
  --config="$PWD/config/tag_pose_options.yaml" \
  --output="$HOME/vision_data/tag_pose_video_01"
~~~

--video指定原始录像；--camera读取已标定K/D；--config默认ID16/80mm及实验选值；--output是新结果目录。默认打开窗口，q/Esc结束；Ctrl+C也会请求主循环退出并保存数据。没有桌面时加--display=false；只想先试一段时加--max-frames=300。无需重新录标定视频，也不必让ID16每帧可见，消失的帧会明确记录。

#### 13.11.3 USB实时只读实验

此处为“相机直接连接运行程序的电脑”的通用本机示例。11-02用户已明确相机固定在ROV并连接Pi，当前实验请优先按§13.12在Pi运行；笔记本的/dev/videoX不代表Pi上的设备。

先退出占用相机的FFmpeg/opencv_demo，确认当前设备；不要把历史/dev/video3当永久编号：

~~~bash
v4l2-ctl --list-devices
~~~

若本次采集节点仍为/dev/video3：

~~~bash
./build/tag_pose_preview \
  --device=/dev/video3 \
  --camera="$HOME/vision_data/calibration_wet_01/results_03/camera_wet.xml" \
  --config="$PWD/config/tag_pose_options.yaml" \
  --output="$HOME/vision_data/tag_pose_static_01"
~~~

--device替换--video，二者只选一个。程序请求MJPG和XML中的1280×720、配置中的30fps；首帧实际尺寸不符即报错，不用错误内参继续算。保持调焦、图像模式与湿光路不变；设备接受请求不证明真实曝光率或时延，实测另看记录。

**可选精度检查（不阻塞§13.14的ROS原型）。** 如需量化误差，再固定相机记录散布，或保持姿态/高度移动已知50mm、100mm，比较两个停稳段p_LC均值差与尺量值。只需同一ID，无需反复手扶录“静止”CSV。当前先看实时方向、尺度量级和连续性。

#### 13.11.4 输出、选值与已验证边界

每次结果目录有pose.csv、run_info.yaml、camera_used.xml和options_source.yaml。后两者是原XML/配置的只读副本；若--tag-id覆盖配置，实际ID以run_info和CSV为准。run_info记实际输入/版本、相机候选状态、尺寸/目标几何、帧数/有效数/歧义数、选值与退出原因。程序退出码0只表示该次有有效几何帧，2表示没有有效帧，1表示参数/输入/运行错误，不表示米制精度验收通过。

CSV重点看time_s、valid、reason、candidate_x_L_m/y/z、height_m、rms_px；其余包含相机RPY、完整R_LC、原角点和处理耗时。仅valid=1的行用于初步定位统计；ambiguous_pose/reprojection_error保留候选值供排查，无候选/丢检写nan；不得把失败行或上次值当观测。target_not_found时终端会列seen_ids，便于判断是否看到了其他标签。固定target_id避免未知地图下切换ID导致坐标原点跳变；手动--tag-id=其他ID可单独试验，但会更换局部参考系。

所有试验选值在config/tag_pose_options.yaml：max_reprojection_error_px默认3.0为单帧门槛，不是之前标定留出总RMS的2.3；ambiguity_error_gap_px=0.15且两解旋转差>=5°时标歧义；min_edge_px=35、边距4、max_hamming=0。改YAML后重启程序、新建结果目录；不在运行中热加载，不靠放宽门槛替代真实误差检查。

录像time_s=frame_index/文件FPS；相机time_s为read返回后steady_clock相对首帧的时间，不是硬件曝光时刻或ROS时间。processing_ms含灰度转换/检测/PnP，不含采集等待、显示和落盘，不等于端到端时延。录像read=false仍无法区分正常EOF与解码错误。

验证：WSL Ubuntu24.04/GCC13.3/OpenCV4.6.0/AprilTag3.3.0，9个新增定位GTest和9个旧标定GTest全部通过，CTest两个汇总入口；含非零旋转的逆变换/RPY还原、100mm位移、报告K/D强畸变/正视合成投影、歧义/坏帧/丢检、真实36h11图案合成MJPEG→CLI→CSV、尺寸拒绝和不覆盖。显示/画轴/waitKey用Qt offscreen通过，不能称实际桌面/USB验收。Jazzy colcon构建与ros2 run rov_localization tag_pose_preview --help通过，仅证明安装入口，不是ROS节点。临时录像/结果由正式夹具清理；未读取用户原视频、未接实际相机、Pi或推进器，真实精度待上述实验。

### 13.12 当前接法：相机固定ROV、Pi采集求解、Linux笔记本操作（2026-11-02）

用户已确认相机固定在ROV、USB连接机载Pi，笔记本经网线连接Pi。无需拆相机或重写0.2.0求解代码。数据流是Pi本机相机→tag_pose_preview→Pi本地CSV/SSH数值→笔记本scp取数据；窗口可选SSH X11转发。初次只做只读实验，不需启动ROS图像链或手柄控制。相机刚性固定不自动改变内参；继续保持标定分辨率/调焦/湿光路，若光路变更再重核。

以下沿用仓库deployment文档的示例pi@192.168.50.2，实际用户名/IP若不同，替换为已可用的SSH目标。本轮未远程复核设备。源码包先放笔记本~/Downloads；XML以下按笔记本上次results_03路径举例。只传源码和XML，Pi是aarch64，不能复制笔记本x86 build目录。

**笔记本本地终端：准备Pi目录并传文件。**

~~~bash
ssh pi@192.168.50.2 'mkdir -p ~/vision_tools/tag_pose_01 ~/vision_data'
scp ~/Downloads/rov_localization_20261102.tar.gz \
  ~/vision_data/calibration_wet_01/results_03/camera_wet.xml \
  pi@192.168.50.2:vision_tools/tag_pose_01/
ssh pi@192.168.50.2
~~~

第一条在Pi上创建目录；scp的两个源是笔记本文件，目标相对Pi用户家目录；最后登录Pi。内参若已存在Pi，可直接使用其实际路径，不重复传。无需传1.45GB标定录像。

**下面均在Pi的SSH终端：依赖、原生编译、查询相机。**

~~~bash
sudo apt update
sudo apt install -y build-essential cmake pkg-config libopencv-dev libapriltag-dev v4l-utils

cd ~/vision_tools/tag_pose_01
tar --keep-old-files -xzf rov_localization_20261102.tar.gz
cd rov_localization
cmake -S . -B build -DROV_LOCALIZATION_WITH_AMENT=OFF \
  -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j2

v4l2-ctl --list-devices
~~~

apt需要Pi可访问软件源，已有依赖可跳过安装；BUILD_TESTING=OFF减少Pi上的构建工作，正式测试已在开发机跑过，不等于Pi精度验收。这里不需要source ROS或USTROV。--list-devices输出要看USB Camera对应的节点；后续示例假定采集节点为/dev/video0，仅为示例，按Pi输出替换。可用v4l2-ctl -d /dev/video0 -D和--list-formats-ext核其为Video Capture且支持标定模式，不选Metadata节点。

**Pi的SSH终端：先无窗口运行，SSH中会直接打印状态/位置。**

~~~bash
./build/tag_pose_preview \
  --device=/dev/video0 \
  --camera="$HOME/vision_tools/tag_pose_01/camera_wet.xml" \
  --config="$PWD/config/tag_pose_options.yaml" \
  --output="$HOME/vision_data/tag_pose_static_01" \
  --display=false
~~~

--device读取的是Pi本机设备；--display=false避免在无桌面的Pi上创建窗口。CSV仍完整记录，Ctrl+C结束并保存。若目标标签不可见，target_not_found会列出seen_ids；保持固定ID做位移比较，不在未知地图下自动切换原点。处理率以实际Pi记录判断，不能把请求30fps称已达到30Hz定位。

**实验操作。** 相机保持安装，手动小幅移动ROV检查ID16图像和位姿，推进器停转。固定静止/尺量是可选精度检查，不是继续ROS接入的要求。相机位置不等于机体中心；后续用机体状态时粗测T_BC的平移和朝向。当前计划见§13.14。

**笔记本本地终端：取回本次结果。**

~~~bash
mkdir -p ~/vision_data/pi_results
scp -r pi@192.168.50.2:vision_data/tag_pose_static_01 \
  ~/vision_data/pi_results/
~~~

将取回的pose.csv/run_info.yaml与已知位移/停稳时段一起分析。不要在Pi的SSH终端执行这条取回命令而误把目标仍放Pi。

**需要图像窗口时再启用X11转发。** 在笔记本有桌面的本地终端另开ssh -X pi@192.168.50.2，进入Pi后echo "$DISPLAY"应有值（常见localhost:10.0，由SSH自动设置，勿手写）。需Pi有xauth且sshd允许X11Forwarding；笔记本桌面需提供可用X显示。条件未满足时先继续display=false并回传具体输出，不直接改SSH服务配置或重启。

已具备转发时，在这个SSH终端进入同一包目录，用QT_X11_NO_MITSHM=1 ./build/tag_pose_preview运行同样参数，去掉--display=false并使用新结果目录；计算/采集仍在Pi，窗口出现在笔记本。此为临时实验显示，不代表ROS图像话题或低时延传输已实现；显示可能影响处理率。当前没有在实际Pi验证此图形链，先以无窗口数值/CSV实验为主。

### 13.13 Pi水中记录分析：已跑通与待验收项（2026-11-02～03）

**11-03最新97帧记录。** 用户随后更新第三份文件，CSV哈希b721d2dd...、run_info为97帧/97有效、41.7318s，全部reason=ok，无未检出/拒绝/歧义标记，正常interrupted退出。用户再次确认仍有手扶或轻微漂动，因此只确认本次单标签连续观测，不宣称静止噪声通过。RMS均值0.816898px、97帧合并RMS=0.821083px、最大1.017990px；估计高度均值26.7469cm、范围26.2368～27.2270cm。定位处理约2.3004帧/s，平均processing_ms=376.449ms，不等同曝光到输出时延。

| 最新97帧整段位置变化（含实际运动） | X | Y | Z |
|---|---|---|---|
| 样本标准差（mm） | 10.621 | 5.493 | 2.950 |
| 最大减最小（mm） | 40.235 | 20.708 | 9.902 |

该表不能作不同动作下的算法精度比较或纯静止噪声。相邻位置变化最大约10.078mm、相对转角最大1.111°；没有明显大角度翻转证据，不代表绝对姿态准确。完整R_LC用于相对转角，原CSV保持只读。

**当前下一步：ROS原型接入。** 用户明确效率优先，原100mm端点尺量和固定静止统计改为可选，不再作为算法运行或ROS接入前置。直接推进§13.14：单ID相机位姿在线显示→机体变换/真实状态→纵向小幅到点。精度未独立验收的事实保留；方向、尺度量级、失效时不发旧数据，以及闭环前的执行器方向/停止行为仍需检查。

以下保留69帧手扶记录及119帧运动记录，分别为不同实验，不能当作最新数据。

**11-03新增记录。** 已收到不同内容的69帧CSV和匹配run_info，SHA256为1f2761c6...，旧119帧为3057ba51...。新记录33.9385s、63有效（91.30%）、2角点边缘拒绝、4未检出；前0～30.9557s连续63帧有效，失败均在末尾。约2.0036帧/s、平均processing_ms=437.26，仍不是30Hz定位或曝光时延。有效帧RMS平均0.442325px、中位0.417025px、最大0.719357px；高度26.1719～27.5228cm、均值26.7934cm。图像拟合好不能代替尺量定位精度。

| 新记录位置量 | X | Y | Z |
|---|---|---|---|
| 有效63帧样本标准差（mm） | 17.932 | 6.768 | 3.693 |
| 有效63帧最大减最小（mm） | 58.583 | 28.702 | 13.509 |

上表是整段变化，不先称静止噪声。X首末改变-42.941mm；0～5s的X均值-13.300mm，而25～30s为-53.453mm。与此同时，原始四角均值中心从首帧(759.65,393.36)px到最后有效帧(715.74,539.17)px，图像中标签下移约146px；不能只归因PnP输出漂移。31.4127s角点v=717.78px已超过当前720高图像的4px边距要求，随后丢检。用户随后明确为“手扶保持位置”，因此统计包含实际手扶运动与视觉误差，不能凭该记录将两者分离，也不选择“最好看”的小段作为全程静止验收。

当时建议简单支撑后补静止/尺量，现已由§13.14原型路线替代，作为可选检查保留。以下首轮运动记录是历史证据，不与69帧或最新97帧混为同一试验；原数据不修改。

用户在Pi运行后提供run_info.yaml与pose.csv（119行），随后明确水中拍摄、离底约10～30cm、并非全程静止。即使目录名为tag_pose_static_01，也必须按运动记录分析。已读取两份原文件并以只读JS重算，未编辑/过滤覆盖原CSV，也没有增加运行代码、阈值或临时报表文件。

| 量 | 本次结果 | 正确解释 |
|---|---|---|
| 设备/程序 | Pi路径、/dev/video0、0.2.0、1280×720、ID16/80mm | 用户设备上的真实采集→检测→PnP→CSV已跑通；并非本机远程测试 |
| 记录跨度/帧数 | 58.3675s，119帧 | steady_clock读取后时间，不是曝光时间 |
| 有效帧 | 77/119，64.71% | 全段含40个未检出ID16的帧，不能视为标签一直可见时的识别率 |
| 检出指定ID后的质量通过 | 77/79，97.47% | 另外2帧重投影RMS为3.07555/3.19855px，被现有3px门槛拒绝 |
| 歧义标记 | 0帧 | 只表示启发式检查未标歧义，不保证姿态真值正确 |
| 有效帧RMS | 中位0.88691px，95分位1.54481px，最大2.23071px | 仅限valid=1，不是厘米位置精度 |
| 有效帧平面垂距 | 0.243725～0.316310m，中位0.273873m | 与大致高度同一量级，不证明高度准确或10cm工作距离通过 |
| 处理间隔/速度 | 均值0.49464s，约2.0217帧/s | 不是相机报告的30fps；该速度不等于端到端时延 |
| processing_ms | 平均432.713ms，95分位546.829ms | 当前计时含灰度/检测/PnP，尚未分段，不能直接归因某一个函数；不含采集等待/显示/落盘 |

时间结构：开头26帧（0～11.30s）未检出ID16；13.916～50.944s有72帧连续有效；末尾也有多帧未检出。数据不能判断ID16是否离开画面、被遮挡、近距离裁切或检测失败，也不能据此声称其他ID均未识别。原CSV只记录指定目标，不含全部seen_ids列表。

相邻且都有效的帧中，最大位置变化约94.79mm，发生43.138→43.644s（约0.506s）；最大旋转变化15.368°发生42.108→42.715s，是不同帧对。旋转变化用完整R_LC的相对转角计算，避免欧拉角±180°环绕误判。用户实际在移动，缺少真值/动作时间标记，不能把这些量当定位跳变误差、静止标准差或定位精度。旋转矩阵正交误差约1e-12、行列式约1，只证明数学表示一致。

**历史操作建议。** 本记录后曾建议先支撑静止再尺量，11-03已取消前置性质；当前实验见§13.14。不因运动数据要求重标或放宽门槛。10cm高度的完整可见性未证明；处理慢的原因和端到端时延仍不能由processing_ms单值确定。

**当前完成边界。** 真机Pi采集/单标签相机位姿/记录已得到用户设备证据；静止稳定性、已知位移尺度、地图/T_BC、ROS状态和视觉控制闭环仍未验收。原有§13.11软件测试及§13.12部署说明保留，本节更新后续真实运行进展。

### 13.14 当前实际实验计划：先跑通原型（2026-11-03）

用户明确以效率、基础可运行和合理实验误差为目标。本节替代此前“必须先静止统计、再100mm尺量”的推进顺序；这些可选精度检查以后按需要做。已有湿标定XML和单标签连续观测足以继续接ROS，不需要再录标定视频或先测齐16张标签。

| 顺序 | 要做的真实实验 | 软件工作与当前状态 | 用户现场操作与完成标志 |
|---|---|---|---|
| 1 | 实时看到相机位置、姿态和标签画面 | 0.3.0已实现：Pi复用usb_cam发压缩图像，lab运行已有检测/PnP的ROS包装及RViz；23项软件测试通过，现场待运行，见§13.15 | ROV保持现有相机安装，约25cm附近看完整ID16；推进器停转，手动小幅平移/转动，再遮挡一次。图像和位姿响应一致、尺度量级合理，遮挡后无新pose、恢复可继续 |
| 2 | 得到机体位置、航向及真实状态 | 粗测T_BC并做坐标变换；先定义Z向上的局部世界，再建立软件home；复核USTROV IMU/压力和C++估计器，补控制所需速度/角速度 | 标明机头方向、相机图像向上对应哪个机体方向，尺量相机相对选定机体参考点的三向偏移；手动前移时home X增加，左移Y增加，转向符号正确 |
| 3 | 真机控制计算只读运行 | 接真实反馈和短程参考，输出拟用控制量供查看，随后另批实现真机执行入口；保留仿真控制入口 | 电机不由此计算驱动，手动改变误差，看拟用推力/力矩方向；确认时间/丢标超时和命令源切换 |
| 4 | 沿缸长边低速小幅到点 | 确认实际推进器通道、低幅响应、限幅和停止，接唯一执行命令源；纵向位置与航向反馈，深度仅监测 | 前方先选5～10cm量级且标签全程可见的目标；减小误差、到点附近停止持续推进，记录误差和时间。只沿长边起步，后方目标不默认触发大转弯；姿态/浮力不能保持时先处理该问题 |
| 5（需要时） | 跨标签更大范围运动 | 只测路线附近2～4张标签位置/朝向，添加局部地图和连续性检查 | 原点不随ID切换而变；扩大路线前核实际视野与机体余量 |

当前97帧的像素RMS不等于厘米位置误差。首个10cm左右的到点实验可先讨论几厘米的任务容差，结合机体余量、观测晃动和实际动作设定；不用先追毫米精度，也不能用与目标行程相当的容差宣称跟踪成功。单标签范围不够就做小片地图，不靠隐藏丢检跨越无反馈区域。

**已实现的部署选择。** Hippo官方教程的开头框图将robot/camera Pi的compressed图像与camera_info、offboard PC的decoder/rectifier/apriltag/vision_ekf分开，说明的是这套视觉链，不是整个机器人系统都在板外。按该拓扑，Pi相机仍接原USB，lab经以太网运行检测和定位；用户仍希望最终Pi独立计算，本节点不绑定机器，可迁回Pi并关闭调试图像。Pi在现有USTROV系统还承担Agent/飞控串口、传感器桥、混控和执行器桥。现有Pi工具约2.3Hz不是硬件性能上限；先测解码/检测/PnP分段耗时再优化。完整Hippo视觉EKF未接入，这批是复用现有C++检测/PnP的ROS接口。[官方图像拓扑原文](https://hippocampusrobotics.github.io/docs/contents/getting_started/apriltag_localization.html)。

入口usb_camera.launch和tag_pose_view.launch已创建，均XML，使用方法见下节。输出为标签局部系的相机PoseStamped，不是机体Odometry。源时间戳保留，断图不重复发旧pose；Pi/lab时钟核对后才能估算跨机延迟。文件/函数和状态所有权见[总体设计§13.13](docs/PATH_TRACKING_DESIGN.md#1313-面向实际水缸的最小原型计划与函数设计2026-11-03本批已实施)。

**现在现场只需核对依赖，不补录数据。** 在Pi的SSH终端执行：

~~~bash
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix usb_cam
dpkg-query -W ros-jazzy-usb-cam
~~~

source加载系统ROS；prefix检查采集驱动是否已安装并被当前环境找到；dpkg-query检查apt安装版本。找不到包只表示需要安装，不表示相机故障。lab本地终端执行printenv ROS_DISTRO确认ROS发行版；两机沿用现有有线DDS环境。第一批不需要启动USTROV core/joystick，也不需要解锁。实际构建与启动命令如下。

### 13.15 ROS单标签可视化：0.3.0交付与操作（2026-11-03）

用户已确认§13.14方案并要求实施。本批新增tag_pose_node.h/.cpp、tag_pose_node_main.cpp，复用既有AprilTagDetector和TagPoseEstimator；新增两个XML launch、两份ROS配置、一份RViz配置和test_tag_pose_ros.cpp，更新构建/依赖。原标定/PnP算法及质量门槛不变。节点不发布执行器命令，不连接PX4，不输出机体速度、home或Odometry。旧tag_pose_preview仍可用，但采集时不要同时占用同一个/dev/video0。

**1. 准备源码。** 修订源码包为Control_Sys_AUV/tmp/delivery/rov_vision_ros_20261103_r2.tar.gz，修正Pi实装usb_cam 0.8.1的格式配置及仅构建启动包的命令；旧包用户按第4步现场修改即可。包含src/rov_localization、src/rov_bringup、README和总体设计，不含build/install、用户标定或录像。假设已放到lab的下载目录，在lab本地终端：

~~~bash
mkdir -p ~/vision_tools/ros_vision_01
tar -xzf ~/下载/rov_vision_ros_20261103_r2.tar.gz -C ~/vision_tools/ros_vision_01
ssh pi@192.168.50.2 'mkdir -p ~/vision_tools/ros_vision_01'
scp ~/下载/rov_vision_ros_20261103_r2.tar.gz pi@192.168.50.2:vision_tools/ros_vision_01/
~~~

mkdir建立本批工作区；tar解出源码；ssh只建立Pi目录；scp传源码压缩包，不传lab的x86构建。IP按现有有线连接，若使用ustrov.local则替换地址。已有完整Control_Sys_AUV源码的用户也可在ROV_Control中构建对应两个包，不必再建一份工作区。

**2. Pi安装采集驱动并安装启动包。** Pi的SSH终端：

~~~bash
sudo apt update
sudo apt install ros-jazzy-usb-cam ros-jazzy-compressed-image-transport python3-colcon-common-extensions
cd ~/vision_tools/ros_vision_01
tar -xzf rov_vision_ros_20261103_r2.tar.gz
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rov_bringup --packages-ignore rov_localization --symlink-install
source install/local_setup.bash
~~~

apt安装现成C++相机驱动、JPEG传输插件和colcon；Pi本批只构建rov_bringup的启动/配置安装，不编译定位算法。packages-ignore使colcon不把源码中的rov_localization作为本次待加载的工作区依赖，否则仅packages-select会查找尚未构建的package.sh。此命令适用于交付包的两包工作区；以后Pi也运行定位时按第6步构建两包，不忽略定位包。Pi安装依赖时需要可用互联网/DNS，单独网线接lab不自动共享上网。已安装的依赖不必重复apt。驱动camera_info_url留空会提示未标定，本节点使用既有XML，不使用这个未标定CameraInfo。保持1280×720和原光路。

**3. lab构建定位。** lab本地终端：

~~~bash
sudo apt update
sudo apt install build-essential cmake pkg-config libopencv-dev libapriltag-dev \
  python3-colcon-common-extensions ros-jazzy-rclcpp ros-jazzy-tf2-ros \
  ros-jazzy-diagnostic-msgs ros-jazzy-rviz2 ros-jazzy-launch-xml
cd ~/vision_tools/ros_vision_01
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
  --packages-select rov_localization rov_bringup --executor sequential \
  --symlink-install --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/local_setup.bash
~~~

packages-select只构建这两个包；sequential避免包间并行，-j2限制编译并行；symlink-install方便配置修改；BUILD_TESTING=OFF避免现场构建正式测试；RelWithDebInfo同时优化和保留调试信息。先加载系统ROS，再叠加本工作区；新终端需重新source。两端保持原有DDS有线配置和相同ROS_DOMAIN_ID，不因这个包切换现有通信环境。

**4. 启动采集和定位。** 先停止旧tag_pose_preview/ffmpeg/opencv_demo对相机的占用。Pi的SSH终端在已source环境中运行：

~~~bash
ros2 launch rov_bringup usb_camera.launch vehicle_name:=uuv00 device:=/dev/video0
~~~

该命令只采集相机，发布/uuv00/vertical_camera/image_raw/compressed。vehicle_name确定命名空间和光学frame；device指定Pi本地设备。Pi实装0.8.1拒绝旧配置mjpeg，节点因此退出，lab诊断为waiting_image且received_frames=0。现配置改为mjpeg2rgb：相机MJPEG→Pi解码RGB→compressed_image_transport编码JPEG→lab解码/定位；有额外Pi开销，尚未测量现场性能。raw_mjpeg虽列为支持格式，但上游直通分支有已报告的不匹配问题，本轮不直接改用它。[上游问题记录](https://github.com/ros-drivers/usb_cam/issues/346)。

旧包现场最小修复：在Pi执行下列命令，只修改采集参数；camera_config显式加载源码文件，无需重编译或重新传整包。lab定位节点可保持运行。ros2 pkg prefix应返回压缩插件安装路径；若找不到，再联网安装ros-jazzy-compressed-image-transport。

~~~bash
cd ~/vision_tools/ros_vision_01
sed -i 's/pixel_format: mjpeg[[:space:]]*$/pixel_format: mjpeg2rgb/' src/rov_bringup/config/usb_camera.yaml
ros2 pkg prefix compressed_image_transport
ros2 launch rov_bringup usb_camera.launch vehicle_name:=uuv00 device:=/dev/video0 \
  camera_config:="$PWD/src/rov_bringup/config/usb_camera.yaml"
~~~

lab本地终端运行（camera_file使用已经生成的results_03文件）：

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/vision_tools/ros_vision_01/install/local_setup.bash
ros2 launch rov_bringup tag_pose_view.launch vehicle_name:=uuv00 \
  camera_file:="$HOME/vision_data/calibration_wet_01/results_03/camera_wet.xml"
~~~

camera_file是lab本地文件路径，非Pi路径；节点加载一次既有K/D；options_file默认安装的tag_pose_options.yaml（ID16、80mm）。启动后出现RViz的标签网格、相机坐标轴和检测画面。红绿蓝轴分别是相机光学X/Y/Z，不能当作机体前左上。定位原点是tag_16，不是上电home；L的Z可能指向缸底，因此相机z负值不代表定位错误。修改目标ID时改options文件并同步fixed_frame:=uuv00/tag_N；ID变化后重启定位节点。

**5. 查看输出和记录。** lab另开终端并加载同一环境：

~~~bash
ros2 topic echo /uuv00/vision/camera_pose --once
ros2 topic hz /uuv00/vision/camera_pose
ros2 topic echo /uuv00/vision/diagnostics --once
~~~

echo --once看一条位姿；hz看有效位姿的实际输出频率，不是配置30fps；diagnostics查看valid、原因、收到/处理/有效帧数，以及decode_ms、detect_ms_including_grayscale、solve_ms。三者是本机计算耗时，不含网络/曝光时延。诊断每帧及250ms健康定时器更新，其频率不能当定位频率。图像未到为waiting_image；丢ID为target_not_found；重复/倒退为non_increasing_stamp；无新图超过2s为image_timeout。所有失败均不重发旧pose/TF，RViz可能保留最后图形，应同时看状态和时间。

手动小幅移动整台ROV，确认图像与位姿对应；遮挡ID16，确认pose停止更新；恢复后继续。暂不要求再录专门静止/尺量试验。需要留记录时使用新的输出目录：

~~~bash
mkdir -p ~/vision_data/ros_vision
ros2 bag record -o "$HOME/vision_data/ros_vision/run_$(date +%Y%m%d_%H%M%S)" --topics \
  /uuv00/vertical_camera/image_raw/compressed \
  /uuv00/vision/camera_pose /uuv00/vision/diagnostics
~~~

Ctrl+C结束并落盘。本批用rosbag保存收到的JPEG/源时间/结果；mjpeg2rgb兼容路径中的JPEG已经在Pi重压缩，不是相机原始码流。旧CLI的CSV流程仍保留，不另外造一份同义在线CSV。

**6. 以后放回Pi计算。** 在Pi安装上述lab编译依赖并原生构建两个包；Pi内参仍可用已有~/vision_tools/tag_pose_01/camera_wet.xml。停止lab定位节点后，在Pi已source的终端运行：

~~~bash
ros2 launch rov_bringup tag_pose_view.launch vehicle_name:=uuv00 \
  camera_file:="$HOME/vision_tools/tag_pose_01/camera_wet.xml" \
  start_rviz:=false publish_debug_image:=false
~~~

采集launch照常在Pi另一个终端运行。只是把同一个节点换机器，图像走本机DDS；小体积pose仍可供lab查看。不能两边同时启动定位，避免同名节点和TF/pose重复发布。若要继续RViz，只在lab运行rviz2、将Fixed Frame设uuv00/tag_16并添加/uuv00/vision/camera_pose的Pose显示；不同时再起一份定位。Pi实际帧率/延迟以运行结果为准，先关闭调试图像，之后依据分段耗时决定是否需要优化检测配置。

**7. 一帧数据示例（说明计算，不是真实测量）。** 相机驱动给图像时间t；ID16四角经detect得到像素，estimate用0.080m外框和XML求T_CL。假设R_CL=I、t_CL=(0.020,-0.010,0.270)m，则p_LC=-R_CLᵀt_CL=(-0.020,0.010,-0.270)m，R_LC=I。publishPose输出frame=uuv00/tag_16、stamp=t、四元数(0,0,0,1)，TF子帧vision_camera_optical同值；RViz画出相机在标签附近的位置。下一帧找不到ID16，就只发布诊断/调试图，不把该位置重新打时间戳发出；没有任何电机指令。

**8. 已验证范围。** WSL Ubuntu24.04/Jazzy、GCC13.3、OpenCV4.6、AprilTag3.3，两个包编译通过；原9项标定+9项定位+新增5项ROS测试共23项通过（3个CTest入口）。新测试用真实编码JPEG经DDS进入节点，验证位姿逆变换、四元数/TF、源时间、调试图、丢标/坏尺寸/JPEG/错frame、重复/倒退时间、断图与恢复及只读配置；正式测试源码保留。两个XML的show-args通过，使用临时合成内参实际启动定位launch并正常SIGINT退出；无ROS旧CLI构建也通过。合成内参/测试目录随后清理。没有接用户USB/Pi、验证跨机网络或实际RViz窗口，因此现场启动成功、真实速度和误差仍需本节操作确认；未修改USTROV或接执行器。

**同日现场反馈与r2修复：** 用户lab日志已显示tag_pose_node/RViz启动；Pi实装usb_cam 0.8.1在旧mjpeg参数下以-6退出，lab收到0帧。r2修正采集参数、压缩插件依赖和Pi构建命令；算法源码未改。用户随后确认RViz显示ID16（原ID6为笔误），并提供有效camera_pose：frame=uuv00/tag_16、p=(-0.0122565,-0.0920249,-0.232123)m，估计光心距标签平面23.21cm。现有publishPose仅在valid时调用，因此在线相机位姿链已运行。两次topic hz的最大间隔分别8.920s/4.820s，第二段末次窗口平均5.101Hz；用户确认有移动、遮挡或离开画面，不能把这些混合记录当作持续可见时帧率。长间隔与失去ID时停发pose的逻辑一致，不反复要求静止CSV；下一步粗测相机安装偏移/朝向，设计机体位姿与home，机体状态与视觉闭环仍待实现。

### 13.16 已安装后，每次重启的视觉启动顺序

适用于已完成§13.15安装、Pi采集且lab定位的当前实验。重启只需恢复进程与终端环境，不重复apt、解压或colcon构建。用户新终端的Package 'rov_bringup' not found且只搜索/opt/ros/jazzy，是没有source本工作区；cd只切目录，不加载ROS包。运行用到的配置为修复后的mjpeg2rgb、ID16、原1280×720湿标定。

**终端A：从lab登录Pi，启动相机。** 相机USB连接Pi、两机用原有网线/IP连接并上电后，在lab执行：

~~~bash
ping -c 3 192.168.50.2
ssh pi@192.168.50.2
~~~

ping用三次请求确认Pi局域网可达；ssh进入Pi，提示符应变成pi@ustrov。已安装依赖后，视觉运行只需两机局域网互通，无需连接互联网。随后在这个Pi终端执行：

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/vision_tools/ros_vision_01/install/local_setup.bash
source ~/ustrov-network/dds-wired-env.sh
ros2 pkg prefix rov_bringup
ros2 launch rov_bringup usb_camera.launch \
  vehicle_name:=uuv00 device:=/dev/video0 \
  camera_config:="$HOME/vision_tools/ros_vision_01/src/rov_bringup/config/usb_camera.yaml"
~~~

三个source依次加载系统ROS、本工作区、现有有线DDS配置（domain0/Fast DDS/原有网卡白名单）；prefix应返回/home/pi/vision_tools/ros_vision_01/install/rov_bringup。launch在Pi启动相机驱动；vehicle_name统一话题/frame前缀，device是Pi相机节点，camera_config明确读取已修复的源码配置，避免误读旧安装副本。保持此终端运行。设备编号若重启后变化，再在Pi执行v4l2-ctl --list-devices确认，不更改图像分辨率。

**终端B：lab本地启动定位和RViz。** 新开lab终端，不SSH：

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/vision_tools/ros_vision_01/install/local_setup.bash
source ~/ustrov-network/dds-wired-env.sh
ros2 pkg prefix rov_bringup
ros2 launch rov_bringup tag_pose_view.launch \
  vehicle_name:=uuv00 \
  camera_file:="$HOME/vision_data/calibration_wet_01/results_03/camera_wet.xml"
~~~

三个source作用相同，但都加载lab本地文件，prefix应位于/home/lab。此launch启动lab的TagPoseNode和RViz；camera_file是lab的湿标定XML，目标ID16由options配置读取。Pi相机和lab定位分属不同进程，两个终端均保持运行，首次完整看见ID16且通过质量检查后产生新camera_pose。

**终端C：lab本地查看结果。** 再开一个lab终端：

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/vision_tools/ros_vision_01/install/local_setup.bash
source ~/ustrov-network/dds-wired-env.sh
ros2 topic echo /uuv00/vision/diagnostics --once
ros2 topic echo /uuv00/vision/camera_pose --once
ros2 topic hz /uuv00/vision/camera_pose
~~~

diagnostics查看valid/reason与输入计数；camera_pose查看一条相机位置/姿态；hz持续统计接收间隔，Ctrl+C只停止该测频命令。若当前没有有效位姿，echo会等待，先根据诊断查看图像是否到达及ID16是否可见。长时间遮挡会停止新pose，不属于source问题。退出视觉实验时，在终端B和终端A分别Ctrl+C停止各自launch。

source只影响当前shell及其后来启动的程序；一个终端source不会改变另一个已有终端，lab的环境也不会由SSH传到Pi。希望新终端自动加载时，可在两机各自的~/.bashrc末尾加入上述三条source，已有行不重复；再source ~/.bashrc使当前终端生效。该操作只加载环境，不自动启动相机或定位。dds-wired-env.sh应为此前已部署的有线脚本；若路径不存在，先核对既有部署位置，勿因本流程自行重设网卡IP或改成localhost-only。

### 13.17 机体视觉 + Hippo IMU/压力融合 + home

2026-11-03用户确认实施。本批新增 `rov_state_estimation`，复用 USTROV 的 C++ EKF 计算库；原检测/PnP继续复用。现在的关系是：Pi相机→lab的TagPoseNode→相机/机体变换→Hippo EKF，同时Pi的IMU/压力桥向EKF提供惯性和高度观测→融合机体位姿/速度→home。新代码运行在lab；以后同一源码可在Pi原生编译，关闭RViz/调试图运行。**当前为只读融合试验，还没有接入真机控制或电机。**

本次自研代码目录 `src/rov_state_estimation`：`FrameAdapter` 负责安装与home变换，`HippoFusion` 负责源时间、压力基准、观测缓存和上游EKF调用，`FusionNode` 负责ROS话题/服务/TF/诊断。文件/函数/时序的完整契约见 [总体设计§13.14](docs/PATH_TRACKING_DESIGN.md#1314-机体观测hippo-ekf-与融合-home2026-11-03)。本节替代先前“纯视觉home”的待实现计划，安装偏移已填入 `src/rov_bringup/config/hippo_fusion.yaml`。

**1. 一次性同步和构建。** 使用新交付包 `rov_fusion_ros_20261103.tar.gz`。它包含三个自研包及本地USTROV f22f647的 `ustrov_state_estimation` / `ustrov_state_estimation_msgs` 两个源码快照，便于在原工具工作区构建相同EKF，不要求lab重新部署整个Gazebo工程。上游源码未改，没有复制Windows/WSL的编译产物。

先停止旧lab定位launch。以下在lab本地执行，假设下载包在 `~/下载`：

~~~bash
cd ~/vision_tools/ros_vision_01
tar -czf "$HOME/vision_tools/ros_vision_before_fusion_$(date +%Y%m%d_%H%M%S).tar.gz" src
tar -xzf ~/下载/rov_fusion_ros_20261103.tar.gz
source /opt/ros/jazzy/setup.bash
sudo apt install libopencv-dev libapriltag-dev libeigen3-dev python3-colcon-common-extensions
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
  --base-paths src/rov_localization src/rov_state_estimation src/rov_bringup \
    src/ustrov_state_estimation src/ustrov_state_estimation_msgs \
  --executor sequential --symlink-install \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/local_setup.bash
source ~/ustrov-network/dds-wired-env.sh
ros2 pkg executables rov_state_estimation
~~~

第一条tar只备份原src，第二条解压更新；apt安装编译依赖，已有依赖不重复下载。`--base-paths`限定这五个包，避免误构建其他控制工程；sequential逐包、两个并行变量限制单包编译并发；symlink-install使多数配置直接对应源码；OFF跳过用户机器上的软件测试编译，RelWithDebInfo优化运行并保留调试信息。最后应看到 `rov_state_estimation hippo_fusion_node`。已有湿标定XML保留原路径，不需重标或重录。

lab将同一包发到Pi：

~~~bash
scp ~/下载/rov_fusion_ros_20261103.tar.gz pi@192.168.50.2:vision_tools/ros_vision_01/
~~~

Pi的SSH终端只更新启动配置：

~~~bash
cd ~/vision_tools/ros_vision_01
tar -xzf rov_fusion_ros_20261103.tar.gz
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rov_bringup \
  --packages-ignore rov_localization rov_state_estimation \
    ustrov_state_estimation ustrov_state_estimation_msgs \
  --symlink-install
source install/local_setup.bash
~~~

ignore明确本次Pi不编译定位/融合依赖，避免colcon查找尚未安装的同工作区package.sh。Pi仍使用现有USTROV传感器桥；本批没有要求重刷飞控或改串口。

**2. 每次启动：Pi负责两个输入入口。** 各终端环境可加入各自~/.bashrc（已有行不重复），source本身不启动节点。Pi使用已有USTROV安装层再叠加工具工作区：

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/USTROV/ustrov_underlay/install/setup.bash
source ~/USTROV/ustrov_ws/install/setup.bash
source ~/vision_tools/ros_vision_01/install/local_setup.bash
source ~/ustrov-network/dds-wired-env.sh
~~~

Pi终端A启动相机（与上一批相同）：

~~~bash
ros2 launch rov_bringup usb_camera.launch vehicle_name:=uuv00 device:=/dev/video0 \
  camera_config:="$HOME/vision_tools/ros_vision_01/src/rov_bringup/config/usb_camera.yaml"
~~~

Pi终端B：**已有core运行时直接复用其imu/pressure，不再执行下面启动命令。** 若当前没有core和Agent运行，使用新的只读入口：

~~~bash
ros2 launch rov_bringup sensors_readonly.launch \
  vehicle_name:=uuv00 start_agent:=true agent_device:=/dev/fcu_data
~~~

该入口只启MicroXRCEAgent和现有px4_sensor_bridge，不启执行器桥/mixer。`/dev/fcu_data`沿用现行core默认串口别名；若实际core一直使用 `/dev/ttyAMA5`，填这个已核验设备。若已有独立Agent但没有传感器桥，则用 `start_agent:=false`，避免争用串口。

在另一个已加载相同环境的Pi/lab终端，最小检查两类输入：

~~~bash
ros2 topic echo /uuv00/imu --once
ros2 topic echo /uuv00/pressure --once
~~~

水平静止时FLU比力z应约+9.81m/s²，角速度接近0；orientation无效标志为-1，融合器不使用这个占位。pressure要求真实水压、单位Pa；旧记录的MS5837压力比例尚未验收，先手动上下移动时观察压力是否随下沉增大。约5cm水深变化对应约490Pa；这是粗查比例，不另设精密标定台。若变化完全不对，先查水压计来源/比例，不能靠改融合噪声弥补。

**3. lab终端启动总入口。** 先停止原 `tag_pose_view.launch`，避免两份同名定位节点。已加载.bashrc环境可省略下面source：

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/vision_tools/ros_vision_01/install/local_setup.bash
source ~/ustrov-network/dds-wired-env.sh
ros2 launch rov_bringup hippo_fusion.launch \
  vehicle_name:=uuv00 \
  camera_file:="$HOME/vision_data/calibration_wet_01/results_03/camera_wet.xml"
~~~

新入口复用原TagPoseNode，并增加融合节点/RViz。仍使用ID16，启动时让它完整可见，允许手扶轻微漂动，尽量减少剧烈运动，直到READY/home已建立。`startup_settle_s=3`只是最低等待；在5Hz合成观测测试中原库倾斜方差收敛和home建立约需25～31s，真实等待以诊断为准，未放宽其3°倾斜方差门槛。若已单独运行TagPoseNode，可加 `start_vision:=false` 只启动融合/RViz。

**2026-11-09手扶只读预览参数。** 用户现场图像源时间差约0.31～0.67s、视觉位姿约0.35～0.64s，日志已出现压力对齐、Tilt aligned和视觉融合启停。按用户要求，`config/hippo_fusion.yaml`现设置`history_s=0.8`、`vision_timeout_s=2.0`、`startup_position_tolerance_m=0.20`、`startup_angle_tolerance_rad=0.5235987756`（30°）；其余检查保留。`setVision()`仍只接纳历史窗口内的观测，`updateReadiness()`使用较宽的位置/姿态差及新鲜度容差，首次通过仍需持续0.5s。它比较当前融合状态与最新视觉状态，图像延迟期间的实际运动也会贡献差值；20cm/30°是预览就绪容差，不是测得误差。上游约7s无新视觉时的Stopping日志由库自己的超时触发，不受这两个位置/姿态容差直接控制。本批只修改运行YAML，无需编译；lab重启launch并显式传`fusion_config:="$HOME/Control_Sys_AUV/ROV_Control/src/rov_bringup/config/hippo_fusion.yaml"`即可读取，Pi采集/传感器入口保持运行。未把该配置作为真机闭环验收参数。

首次视觉/压力源时间相近时，对齐压力高度零点：z=z0−(P−P0)/(rho·g)。因此直接在水里启动即可；这里z是飞控中心到标签平面的高度，不是距水面的深度。相机消息、IMU和压力的源时间均来自Pi；lab接收时间不用于IMU积分。

**4. 查看和最小试验。** lab另开终端：

~~~bash
ros2 topic echo /uuv00/state/diagnostics --once
ros2 topic echo /uuv00/state/pose_home --once
ros2 topic echo /uuv00/state/velocity_body --once
~~~

第一条看READY、home_ready、pressure_aligned及拒收原因；第二条看相对home的飞控板中心，米/四元数；第三条线速度m/s、角速度rad/s，两者都用FLU机体系。依次手动前移、左移、上提和小角度转动，home位置应按前/左/上变化；先保持标签可见。再短暂遮挡，诊断变DEGRADED、IMU继续预测；恢复后位置/姿态重新与视觉接近才回READY，home不自行归零。长遮挡的预测会漂移。

需要把当前位置设为新的home：

~~~bash
ros2 service call /uuv00/state/reset_home std_srvs/srv/Trigger "{}"
~~~

success表示接受请求；须等待请求之后的新视觉和就绪融合状态才完成归零，不用旧缓存立即归零。重设仅影响home，不清除EKF/压力基准。停止IMU或其源时间跳变超过0.10s时，不补发伪造状态；显示FAULT需重启lab融合launch。启动参数/YAML修改后同样重启，当前参数为只读。

可选记录一次短实验，无须再生成旧静止CSV：

~~~bash
mkdir -p ~/vision_data/fusion
ros2 bag record -o "$HOME/vision_data/fusion/run_$(date +%Y%m%d_%H%M%S)" --topics \
  /uuv00/imu /uuv00/pressure /uuv00/vision/camera_pose /uuv00/vision/body_pose \
  /uuv00/state/pose /uuv00/state/pose_home /uuv00/state/velocity_body /uuv00/state/diagnostics
~~~

**5. 一帧怎样流通。** 用户原相机消息p_LC=(-.0122565,-.0920249,-.2321226)m，经R_BC/t_BC杆臂校正和R_WL翻转，视觉飞控中心p_WB≈(-.0091683,+.0250792,+.3488862)m。这帧只是一条观测，姿态/位置与IMU和压力进入EKF；融合不会承诺逐字等于视觉。若融合稳定后首次输出也接近此状态，就以其位置及约-89.45°水平航向建立home，初始home位置为零。下一段无新图像但有新IMU时继续预测；压力增加约490Pa，对齐后的高度观测下降约0.05m；新的AprilTag位姿再校正水平位置与完整姿态。

**6. 当前边界和验证。** 完整函数设计见总体设计§13.14–13.15。单标签定位范围、粗测外参、飞控板中心近似IMU点和压力点高度变化一致，是当前原型假设。没有全标签地图、DVL、实机闭环或新的米制精度结论。上游不导出完整协方差，本批输出PoseStamped/TwistStamped，不填零伪造Odometry；上游完整姿态融合仍使用0.01四元数分量噪声，位置标准差参数不改变这项权重。

11-03软件验证（WSL Ubuntu24.04/Jazzy）：新增12项GTest（3项几何、8项真实EKF库、1项ROS端到端）和原23项视觉/标定测试全部通过，共35项。覆盖非零/倾斜姿态、用户一帧对应的解析场景、q/-q交替、5Hz视觉延迟、200/250Hz IMU、平移/升沉、遮挡转向、异常时间、home重设及IMU断流不补状态；不是硬件传感器精度测试。三个自研包和两个上游依赖构建通过；两个新XML参数解析、YAML/RViz解析、含视觉节点的无界面总launch实际启动和SIGINT正常退出通过；Pi只构建bringup的包选择在WSL复现通过，不称ARM编译。11-03交付时真实融合待运行；11-09已收到Pi/lab运行日志，压力/倾斜对齐通过，新预览参数已由运行节点参数确认生效但仍未READY/home；后续诊断修正见§13.18。首次12s初始化试验未通过，原库倾斜方差还未收敛；保留原门槛，延长观察后5Hz的两个场景首次READY为26.00/30.97s，ROS例home约25.01s。正式C++测试保留；临时合成内参/启动夹具已清理，build/install/log由Git忽略。

### 13.18 未就绪原因与首次故障诊断（2026-11-09）

用户已确认放宽参数确实加载，但视觉融合启动后约6分45秒仍未READY；随后出现IMU_RECEIVE_STALE和FAULT_IMU_GAP_RESTART_NODE。这是两个先后发生的问题。此前诊断把所有初始化未通过原因统一写成“保持静止”，且未展示实际位置/角度差，无法据旧记录定位前一个问题。后一个问题触发后，内部IMU时间冻结、外层仍接收新IMU；原压力回调继续对冻结时间检查，产生大量次生拒收。因此当前IMU接收年龄很小与锁定故障可以同时存在。

本批沿用原EKF、时间窗口和READY判定，只修正诊断与故障后的输入处理。启动日志带“诊断v2”；输出字段`diagnostics_version=2`可确认运行的是新程序。

| 字段/状态 | 如何解释 |
|---|---|
| `filter_update_count` / `output_count` | 前者是得到有限EKF输出的计算次数，后者是ROS状态发布次数。前者增长而后者为0，说明计算在进行但首次就绪尚未通过 |
| `readiness_blocker` | 第一项未通过的条件；每项的布尔值也同时发布，多个失败可同时存在 |
| `WAIT_FRESH_VISION` / `WAIT_FRESH_PRESSURE` | 参与本次检查的观测年龄超限或时间超前；检查`vision_age_s`/`pressure_age_s`和对应timeout |
| `WAIT_TILT_ALIGNMENT` | 上游倾斜估计尚未有效；不是位置差或姿态差超限 |
| `WAIT_POSITION_AGREEMENT` | 当前融合位置与最新视觉位置的三维距离超过`position_tolerance_m`；查看`position_error_m` |
| `WAIT_ANGLE_AGREEMENT` | 两个完整姿态之间的最短旋转角超过`angle_tolerance_deg`；查看`angle_error_deg` |
| `WAIT_STARTUP_SETTLE` / `WAIT_CONSISTENCY_HOLD` | 最低启动等待尚未结束/各项需连续通过0.5s；查看`startup_elapsed_s`与`startup_consistent_s` |
| `gate_check_stamp_ns`、`gate_vision_stamp_ns`、`gate_pressure_stamp_ns` | 同一次检查涉及的源时间。故障或断流后保持最后快照；不能把定时发布的新header当成滤波继续运行 |
| `fault_reason`、`fault_stamp_ns`、`fault_imu_gap_s` | 首次锁定故障、触发时源时间和实际IMU间隔。新观测不再覆盖它，也不再制造压力/视觉时间拒收 |

位置/角度差仍比较当前输出和较早的视觉观测，并非同一时刻的EKF创新量。图像延迟期间的真实运动会贡献差值。本批把它显示出来，尚未替换该判据。没有计算过的误差为NaN；初始化完成后`startup_consistent_s`保留首次通过时的值。故障不自动恢复，重启融合才重新初始化和建立home。

**部署到lab。** 先将本批源码同步到`~/Control_Sys_AUV`。如使用Git，需要先在本地提交/推送本批文件，再在lab拉取；仅本地修改不会自动出现在远端。停止lab旧融合launch，然后在lab构建这一个包：

~~~bash
cd ~/Control_Sys_AUV/ROV_Control
source /opt/ros/jazzy/setup.bash
source install/setup.bash
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
  --base-paths src/rov_state_estimation \
  --executor sequential --symlink-install \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/local_setup.bash
ros2 launch rov_bringup hippo_fusion.launch \
  vehicle_name:=uuv00 \
  camera_file:="$HOME/vision_data/calibration_wet_01/results_03/camera_wet.xml" \
  fusion_config:="$HOME/Control_Sys_AUV/ROV_Control/src/rov_bringup/config/hippo_fusion.yaml"
~~~

`install/setup.bash`加载此前已成功部署的依赖环境；`--base-paths`只发现本批融合包；两个并行变量限制编译资源；本机保留正式测试，lab部署用`BUILD_TESTING=OFF`不额外编译测试；最后source让当前终端使用新安装。Pi采集和传感器桥不需要更新本批代码。

另开lab终端执行`ros2 topic echo /uuv00/state/diagnostics --once`。先确认版本为2，再查看blocker、实际误差、年龄及计数；发生故障时查看fault三项。若需要判断计数是否增长，再取一帧。无需为了这一步重新录制标定或静止CSV。

**数据流例子（构造示例，不是现场测量）：** 当前融合位置(0.1,0.2,0.35)m，最新视觉位置(0.5,0.2,0.35)m，位置差0.40m大于0.20m。`updateReadiness()`保留未就绪状态并记录`WAIT_POSITION_AGREEMENT`，`publishDiagnostics()`将0.40m、0.20m及两者源时间发出，状态发布计数仍为0。若随后IMU源时间跳过0.21s，`pushImu()`记录该间隔并锁定故障，后续压力/视觉直接不接纳；诊断保留首次故障与故障前最后检查快照。

**本批验证。** 本机WSL Ubuntu24.04/Jazzy中融合包构建通过，13项几何/融合单元测试和1项ROS集成测试全部通过。包含720ms视觉延迟、初始化前误差可读、40cm/1rad分别触发位置/姿态阻塞、0.5s连续通过、观测过期、200ms/210ms源时间缺口、故障后继续发送压力/视觉仍保留首因及停止状态发布。复用既有构建目录，没有新增临时测试源码；日志和构建结果位于忽略目录，正式C++测试保留。尚未在lab设备运行诊断v2，不能据合成测试宣称现场READY问题已解决。

## 14. 当前 USTROV 手柄开环与 ROV_Control 接入边界（2026-10-27）

**证据范围。** 用户报告平台已搭建，Linux 操作站 lab 经网线连接 Pi，运行以下 USTROV 入口实施手柄开环。本次读取本地子模块 HEAD `f22f647`；相对历史验收的 `b1208e5`，主要新增有线 DDS 部署、只读 OLED 和手柄四轴增益 51.42，core/bridge/mixer 主逻辑未变。本次没有远程读取两台设备的实际安装版本、重跑控制或修改参数；用户报告不能替代逐项标定记录。旧 §11.13–11.18 是 10-12 的历史检查，不再作为“平台至今未能开环”的判断。

### 14.1 两台电脑上的进程与命令

Pi 的 SSH 终端加载 `/opt/ros/jazzy/setup.bash`、`~/USTROV/ustrov_underlay/install/setup.bash`、`~/USTROV/ustrov_ws/install/setup.bash` 后，运行 `ros2 launch ustrov_bringup core.launch.py`。这启动外部 MicroXRCEAgent 进程（默认 `/dev/fcu_data`、921600）、`px4_actuator_bridge`、`px4_sensor_bridge` 和 `actuator_command_mixer`。串口别名在设备上的实际指向本次未读，不能直接认定等于旧 `/dev/ttyAMA5`。core 默认 vehicle_name 为空、PX4 前缀 `/fmu`，不启动手柄、EKF、视觉定位或轨迹控制器。

lab 本地终端加载 `/opt/ros/jazzy/setup.bash`、`~/USTROV/install/setup.bash` 后，运行 `ros2 launch ustrov_remote_control joystick_control.launch.py`。一个 `joystick_container` 进程加载 `joy::Joy`（节点 `/joystick`）和 `JoyStick`（节点 `/joystick_mapper`），对应 ROS1 的 nodelet 组合思路。source 只改变当前终端环境，不启动节点；SSH 后执行的位置是 Pi。

网络模板见外部 [deployment/README.md](../USTROV/deployment/README.md)：lab `192.168.50.1/24`、Pi `192.168.50.2/24`、domain 0，Fast DDS 只使用指定有线/回环地址。已部署时两端各自加载 `~/ustrov-network/dds-wired-env.sh`（可由各自 bashrc 加载）。SSH 能连通不等于 DDS 已发现；ROS2 的跨电脑消息不通过 SSH，也不以 MicroXRCEAgent 作为 ROS1 master。

### 14.2 消息、函数和时序

~~~text
lab: USB手柄 → joy::Joy → /joy
     → JoyStick::OnJoy → ComputeThrust/ComputeTorque
     → /thrust_setpoint + /torque_setpoint
              ↓ 以太网 DDS
Pi: ActuatorMixerNode::OnThrustSetpoint/OnTorqueSetpoint
     → SimpleMixer::Mix → /thruster_command
     → Px4ActuatorBridge::OnThrusterCommand（缓存）
     → OnOutputTimer（50 Hz，状态机允许后发出）
     → /fmu/in/actuator_motors → Agent → 串口 → PX4 → PWM → 推进器
~~~

`mapping.use_4dof=true` 的含义是 `[Fx,Mx,My,Mz]`，不是 XYZ+航向。按当前轴编号，axes[1]→Fx、axes[3]→Mx、axes[4]→My、axes[0]→Mz；各乘 51.42。Fy/Fz 为零。`JoyStick::OnParams` 支持这个参数运行时更新；参数不因 `ros2 param set` 自动保存回 YAML。

死区另需核实：launch 固定 `deadzone=0.5`。检查到的 [官方 joy ros2 源码](https://github.com/ros-drivers/joystick_drivers/blob/ros2/joy/src/joy.cpp) 在构造函数缓存死区，没有运行时更新回调；因此 `ros2 param set /joystick deadzone 0.05` 返回成功或 get 显示 0.05，不足以证明实际轴处理改变。lab 安装版本本次未读，应检查该版本或将期望值放入启动配置后验证；本次没有改启动代码。

`ActuatorSetpoint` 为 header、xyz、ignore_xyz；当前属于暂用模型下的逻辑控制量，不能把 51.42 尤其三个转动通道直接解释为实测 N/N·m。mixer 的输入顺序是 `[Mx,My,Mz,Fx,Fy,Fz]`，8×6 矩阵只使用前四行，后四路为零。`SimpleMixer::Mix` 做矩阵乘法、Hippo 二次推力曲线逆解、除以 50 rps，再在超过幅值 1 时对全部通道同比缩放。`input_limits` 虽读取存储，但没有参与 `ApplyInput` 运算，不能视为生效限幅。

例：在最终 `/joy` 消息 axes[1]=0.2、其他相关轴为零时，Fx=10.284，前四路矩阵结果为 [-2.571,+2.571,-2.571,+2.571]，逆曲线得到约 19.714 rps 的模型中间量，归一化输出约 [-0.3943,+0.3943,-0.3943,+0.3943]。这不是实际转速/推力测量，也不是 PWM 微秒值。

joy 启动配置自动重复 20 Hz，也可被手柄事件触发。mapper 每次 Joy 回调计算；mixer 收到任一 setpoint 就计算并发布，所以两个 setpoint 不是原子更新，也不是固定 50 Hz 计算。桥另以 50 Hz 定时发送最新缓存。mixer 每 300 ms 检查各输入是否超过 300 ms 未更新，超时归零并在变化时发布；桥独立检查 300 ms 命令新鲜度。多级检查、定时调度和飞控状态响应决定实际停止时延，不能承诺从网络断开起恰好 300 ms 全机停止。

解锁命令的正确格式是 `ros2 service call /px4_actuator_bridge/arm std_srvs/srv/SetBool "{data: true}"`。这是启动序列的请求：IDLE→PRESTREAM（默认 1200 ms 零输出和心跳）→WAITING_FOR_OFFBOARD→WAITING_FOR_ARMED→ACTIVE。服务成功仅表示接受请求，实际状态由 PX4 回报确认；ACTIVE 后输出当前缓存。data=false 或 `~/stop` 请求停止/上锁。`direct_actuator=true` 表示直接电机层接口，不提供可默认依赖的 PX4 姿态/角速度内环。

### 14.3 反馈和自研接口

`Px4SensorBridge::OnSensorCombined` 将 PX4 FRD 的角速度(rad/s)/加速度(m/s²)翻为 ROS FLU，发布 `/uuv00/imu`；orientation_covariance[0]=-1，表示没有姿态测量。`OnSensorBaro` 将压力(Pa)/温度(°C)转为 `/uuv00/pressure`、`/uuv00/barometer_temperature`，不计算深度。时间戳首次按接收时刻建立固定偏移，之后保留源时间差，不是高精度相机/IMU同步验收。

`ustrov_state_estimation` 确有 IMU+压力+视觉 EKF 实现，`OnImu` 驱动预测/输出，`OnBaro` 启动平均标零后换算深度，`OnVision`接收位姿；这些节点没有被当前 core 启动。不能把传感器桥等同定位，也不能假定当前已有 `/uuv00/odometry`。sensor 配置中的输出话题是绝对路径，修改 vehicle_name 不会自动改这些名称。

ROV_Control 可选择在 setpoint 层接 USTROV mixer，或自己完成分配后在 `thruster_command` 层接执行桥，两者须明确择一。现有 `PointTrackingNode` 已用 `HippoAllocator` 并直接发布电机消息，`checkGraph` 会拒绝多发布者；其配套 `hippo_point_tracking.launch` 本来就排除了默认 mixer。未来真机入口可复用 `ustrov_core/launch/px4_hardware.launch.py` 加独立 Agent，但必须先完成真实状态适配、模型/控制量定义、标定与模式接管设计，不能仅改 namespace 后执行旧仿真入口。当前 core 不提供控制源仲裁器。

本次只读审查和同步已有文档；没有新增实现、测试文件、编译或远端硬件动作，也没有提交/改写子模块指针。后续函数设计与用户确认规则继续有效。

### 14.4 从混控数组到 PWM 的阅读补充（2026-10-28）

USTROV 本地仍为 f22f647。本次继续读取手柄、混控、执行桥及包构建声明；未运行电机。PX4 设备所报提交的源码在线获取失败，以下输出层依据官方 v1.16.0 的 [FunctionMotors.hpp](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/lib/mixer_module/functions/FunctionMotors.hpp) 和 [mixer_module.cpp](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/lib/mixer_module/mixer_module.cpp)，不视为设备固件及参数已核验。

三层映射必须分别理解：mixer_matrix 把机体逻辑控制量变成各槽模型推力；bridge 的 motor_input_indices/motor_signs 把槽位映射到 PX4 逻辑 Motor；PX4 输出 Function 把逻辑 Motor 映射到 AUX/MAIN 物理通道，再由 PWM 范围和反向配置产生脉宽。实际线束才决定物理通道对应哪个推进器。direct_actuator 绕过运动控制/分配，不绕过输出范围、解锁门控和输出层非线性处理。

官方 v1.16.0 的 FunctionMotors::updateValues 在 THR_MDL_FAC 有效且非零时还会做非线性变换；因此 USTROV 逆曲线得到的归一化模型转速，与 PX4 输出层采用的控制量语义必须核对，不能默认两处补偿可以直接叠加。reversible_flags 表达带符号电机输入，不等于 PWM Rev Range 或 ESC 已完成双向配置。

条件例子：已解锁并结束启动渐变、PWM 输出、可逆输入、THR_MDL_FAC=0、Min=1100/Max=1900 µs、无输出反向时，output_limit_calc_single 的线性映射为 PWM=1500+400u。§14.2 的 u≈±0.394287 对应约 1342/1658 µs；启用该通道输出反向时二者交换。若沿用10-12截图AUX1..4→Motor1..4，则逻辑电机按此进入AUX1..4；不能把旧截图当当前配置。1500来自本例范围中点；Disarmed参数是另一种状态下的输出，不能凭其数值证明电调实际停转点。50 Hz 是桥更新命令频率，400 Hz 若仍配置则是PWM波形重复频率，二者不同。

若未来仅替代手柄生成“向前开环”输入，可按明确的无量纲等级s输出Fx=51.42s、其余通道为零，持续发布两条setpoint并更新stamp/ignore字段；这是接口设计例子，尚未新增入口。只允许一个命令来源。向前0.2m/s需要速度反馈控制器，向前0.2m需要位置参考/轨迹与状态反馈，不能把这两种目标直接填入thrust_setpoint.x。

包与运行时的对应示例：ustrov_core目录通过package.xml声明包身份；CMakeLists把main.cpp和px4_actuator_bridge.cpp编译成一个px4_actuator_bridge可执行文件。启动该文件产生进程，main创建Px4ActuatorBridge节点并spin。一个包可有多个可执行文件、库或仅消息/配置；一个节点实现可分散在多个文件。手柄是另一种部署：joy与ustrov_remote_control两个包的组件，装进同一个component_container进程，成为joystick与joystick_mapper两个节点，对应ROS1 nodelet的部署思路。

## 15. 第1批NMPC代码：模型与积分预测（2026-11-16）

本批按用户确认的总体设计§7.3实现。当前功能是：**给定一个初始状态和未来四输入序列，预测13维状态随时间的变化。** 核心是普通C++/Eigen数学库；独立示例读YAML、写CSV；本批未新增ROS节点。后续第7轮加入代价、约束和优化器，第9轮接入控制周期。十轮计划及理解确认只维护在[MPC学习路线](docs/MPC_LEARNING_ROADMAP.md)。

### 15.1 文件与复用

以下路径相对于`src/rov_control_core/`；新增C++注释沿用现有文件的中文职责、坐标/单位、计算步骤及边界说明风格。

| 文件 | 作用 |
|---|---|
| `include/rov_control_core/prediction/hippo_dynamics.h`、`src/prediction/hippo_dynamics.cpp` | 13状态/四输入/物理参数、状态打包、连续模型和分项力矩 |
| `include/rov_control_core/prediction/rk4_predictor.h`、`src/prediction/rk4_predictor.cpp` | 单区间RK4、整段预测、四元数处理和失败传播 |
| `examples/hippo_prediction_demo.cpp` | 配置→分配估计→预测→CSV/配置快照；没有执行器输出 |
| `config/hippo_prediction_demo.yaml` | 完整教学配置，参数可直接修改；来源为总体设计§7.2基体近似 |
| `test/test_hippo_dynamics.cpp`、`test/test_hippo_prediction.cpp` | 9项连续模型测试、8项积分/预测测试 |
| 现有`CMakeLists.txt`、`package.xml`、`result.h` | 构建/示例依赖声明、CTest与安装；错误码末尾追加`OUTSIDE_MODEL_DOMAIN` |

复用`RobotState`、`Status/Result<T>`、`HippoAllocator`和原有构建方式。轨迹、PD、状态ROS适配与执行链没有改动；未修改USTROV。yaml-cpp只链接示例，核心库仅链接Eigen；`ROV_CORE_BUILD_PREDICTION_DEMO=OFF`可关闭示例依赖。没有安装CasADi/IPOPT等新求解器。

### 15.2 一次预测的函数调用和数据流

```text
main
 ├─ parseArguments             命令行→配置路径和新输出前缀
 ├─ loadConfig                 YAML→DemoConfig
 ├─ runPrediction
 │   ├─ HippoDynamics::create  参数检查、缓存惯量逆矩阵
 │   ├─ Rk4Predictor::create   保存模型、区间时长和内部子步数
 │   ├─ packState             RobotState→13维模型初态
 │   ├─ expandInputSegments    分段描述→每区间一组请求
 │   ├─ HippoAllocator::allocate（逐组）→分配后物理输入估计
 │   └─ rollout
 │       └─ step（每个输入区间）
 │           └─ rk4Substep（每个积分子步）
 │               └─ evaluate（四个RK4阶段）
 ├─ writeCsv                  状态、请求/分配估计及诊断
 └─ writeManifest             本次实际配置和计算摘要
```

`RobotState`中的`p_W`为世界位置[m]，`q_WB`为机体到世界的单位四元数，`v_W`为世界线速度[m/s]，`omega_B`为机体角速度[rad/s]。W为Z向上的固定世界系，B为FLU机体系。`packState()`按位置3、四元数w/x/y/z共4、机体线速度3、机体角速度3的顺序打包；只将`v_W`旋转回机体系，不把时间戳塞进状态数组。

`ControlInput`只含`force_x_N`和三维`torque_B_Nm`，即前向力[N]及滚转/俯仰/偏航力矩[N·m]。分配发生在示例层。`evaluate()`本身不裁剪输入：它依次计算推进力/矩、水动力、重浮力、恢复力矩，再给出四组瞬时变化率；分项力矩保留在`ModelEvaluation`中供诊断。

`step()`把一个输入保持整个预测区间，再执行内部RK4子步；每个阶段状态均从该子步起点构造。旋转矩阵使用中间四元数的单位化副本，四元数变化率使用原中间分量；完整子步末规范化，不强制四元数w为正。`rollout()`把本次`step()`返回的状态交给下一步，最后统一返回状态数组及诊断。对象只保存固定参数和设置，不保存反馈历史、参考轨迹或求解器热启动信息。

例如默认配置：区间时长0.05s，每区间4个积分子步，每子步0.0125s；30组输入对应31个状态节点、1.5s预测时长、480次连续模型评估。程序按顺序算完这些节点，不会等真实时间走过1.5s，也不会在中间收到新反馈。未来NMPC会用这个预测过程评价不同候选输入，再选择第一步控制量。

所有公开计算接口返回`Result<T>`：先检查`ok()`，成功才读取`value()`；失败读取`status()`的代码和中文原因。坏参数、NaN/Inf、零/明显非单位初态四元数、数值溢出、越出恒浮力适用域均不返回有效完整预测。`rollout()`的错误注明区间，`step()`注明子步；上一次成功结果是独立对象，不会被失败调用覆盖。

### 15.3 构建和运行

已在本机WSL Ubuntu-24.04、g++13.3、CMake、Eigen、GoogleTest1.14、yaml-cpp环境运行。下列第一行是本工作区路径；Ubuntu原生开发时换成自己的`ROV_Control`根目录即可，纯数学示例不需要先启动ROS/Gazebo。

```bash
cd /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control
cmake -S src/rov_control_core -B build/nmpc-a \
  -DROV_CORE_WITH_AMENT=OFF -DBUILD_TESTING=ON \
  -DROV_CORE_BUILD_PREDICTION_DEMO=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build/nmpc-a -j2
ctest --test-dir build/nmpc-a --output-on-failure
./build/nmpc-a/hippo_prediction_demo \
  --config src/rov_control_core/config/hippo_prediction_demo.yaml \
  --output-prefix build/nmpc-a/my_first_prediction
```

正常输出为31个状态、480次模型评估，生成`my_first_prediction.csv`和`my_first_prediction.meta.yaml`。再次运行需换新的输出前缀；已有结果拒绝覆盖。`substeps`、每段`steps`必须为正整数。将`substeps`改成−1和使用已有输出前缀，均已验证非零退出并给出具体错误。

本机还加载`/opt/ros/jazzy/setup.bash`、已有USTROV underlay及`install-b/local_setup.bash`，执行了以下兼容性构建，核心库和已有ROS节点两个包均成功：

```bash
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon \
  --log-base build/nmpc-a-ros-log build \
  --base-paths src/rov_control_core src/rov_control_ros \
  --build-base build/nmpc-a-ros --install-base install-nmpc-a \
  --executor sequential \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=RelWithDebInfo
```

这是兼容性检查，不是新NMPC节点启动。若直接增量构建ament目录，也要先加载Jazzy环境。本次首次挂载盘构建出现0.018s文件时钟偏差警告，加载环境后的增量构建已正常完成。

### 15.4 数值验证和日志读法

4个CTest入口均通过，XML中共48项用例：21项规划、10项跟踪/分配、9项连续模型、8项预测。新增检查覆盖独立手算变化率、非零耦合、恢复矩/阻尼方向、非对角正定惯量、解析特例、固定时长四阶收敛、四元数解析旋转及正负号等价、输入保持、错误与适用域传播。

解析特例使用质量2.31kg、前向阻尼5.39N·s/m、推力0.6N、初速度0.1m/s、初始前向位置0m，并特意令浮力等于重力、关闭无关耦合。区间0.05s、仅1个RK4子步时：

| 量 | RK4 | 独立解析值 |
|---|---:|---:|
| 末前向速度[m/s] | 0.1012462339875274 | 0.1012462359869630 |
| 末前向位置[m] | 0.0050317624283510 | 0.0050317615714500 |

该特例隔离积分误差；默认完整配置仍有1.01倍基体重量的浮力和完整水动力耦合。

默认完整预测初态位置(2,2,−0.5)m、偏航30°，世界速度(0.08660254,0.05,0)m/s、机体角速度(0,0,0.2)rad/s；每段请求[0.6N,0,0,0.002N·m]，30段、每段0.05s，推进器归一化指令上限0.4。只把内部子步4改为8，两次均覆盖1.5s、输出31节点，模型评估480→960；31节点中最大单分量差：位置4.32×10⁻¹⁰m、速度3.04×10⁻⁹m/s、角速度1.40×10⁻⁸rad/s。这只比较数值积分精度。

另一次饱和示例持续1个区间。当时请求为前向100 N、偏航0.002 N·m、其余力矩为零。同比缩放系数0.105553，分配估计为前向10.555322 N、偏航0.0002111 N·m，预测使用分配估计值。测试另直接给连续模型100 N，检查模型本身是否再次限幅。

**2026-11-18，前进与滚转共用四台桨。** 使用§15.3的离线示例及同一默认配置，把输入段换成下列三段，各保持0.05 s。该次运行输出4个状态、48次连续模型评估。前两段的 `allocation_scale` 都是1。第三段需要单桨(1, 3, 1, 3) N，程序返回缩放系数0.8798667，分配后的单桨估计为(0.879867, 2.6396, 0.879867, 2.6396) N。用学习路线§0.14的单桨不等式可以复算缩放前的需求。

复现时将默认YAML另存为 `build/nmpc-a/forward_roll.yaml`，保留 `max_thruster_command: 0.4`，用以下内容替换其 `input_segments`。在WSL的ROV_Control根目录运行 `./build/nmpc-a/hippo_prediction_demo --config build/nmpc-a/forward_roll.yaml --output-prefix build/nmpc-a/forward_roll_01`，重复运行时换新输出前缀。

```yaml
input_segments:
  - {steps: 1, force_x_N: 8.0, torque_B_Nm: [0, 0, 0]}
  - {steps: 1, force_x_N: 0.0, torque_B_Nm: [0.04, 0, 0]}
  - {steps: 1, force_x_N: 8.0, torque_B_Nm: [0.04, 0, 0]}
```

CSV每行对应一个预测节点；该行的输入控制从此节点到下一个节点的区间。31行中的末行只有状态，后续输入/诊断列留空。重点字段：

| 字段 | 含义 |
|---|---|
| `prediction_step`、`prediction_time_s` | 预测节点编号及相对起点的数学时间，不是ROS接收时间 |
| `pred_p_W_*`、`pred_q_WB_*`、`pred_v_B_*`、`pred_omega_B_*` | 模型预测，坐标/单位写在列名中 |
| `request_*` | 示例请求的四分量物理输入 |
| `allocated_estimate_*` | 分配器返回的静态输入估计；示例实际交给预测器的值 |
| `thruster_0_N`…`thruster_3_N`、`throttle_0`…`throttle_7` | 分配计算的单桨推力及八槽指令；本构型后四槽为零 |
| `allocation_scale` | 共享推力约束造成的同比缩放；小于1表示请求被缩小 |
| `min_submergence_margin_m` | 该区间各RK4阶段及输出的最小浸没高度余量 |
| `max_quaternion_norm_error`、`model_evaluations` | 规范化前最大范数偏差、该区间连续模型调用次数 |

侧文件保存实际读入的参数/初态/输入段及规范化后初态，并标明`state_kind: prediction`和`input_source: allocation_estimate`。画默认预测时，可先看世界XY路径，再看三轴速度/角速度与输入；有实录对照时必须以同一源时间、同一坐标叠加，不能把`pred_*`复制成“反馈”。

### 15.5 Gazebo短时对照与保留问题

本机已实际运行Gazebo Sim 8，复用现有Hippo与C1有限输入入口，ROS domain 84、仅本机发现、Gazebo独立partition；没有连接真实设备。underlay为`~/rov_sim/USTROV/ustrov_ws/install`，旧控制入口来自`install-b`。全部本次启动的仿真/输入进程已退出。11-18已清理教学中间输出与测试报告。下表直接给出已取得的结果。原始Gazebo采集与相应复现配置、脚本在忽略目录`build/nmpc-a/`。

**参数核对。** 运行世界导出的SDF中重力为(0,0,−9.80)m/s²、物理步长0.004s；浮力插件源码固定乘9.81。实际使用的安装目录Hippo xacro展开为21个link：基体2.31kg，20个附属link各10⁻⁵kg，总质量2.3102kg；附属惯量和活动桨关节不能由基体惯量自动代表。本批仍明确使用`hippo_base_approx`，没有仅把总质量塞进去就称整机精确模型。推进器上升/下降时间常数在展开SDF中均为0。

**零输入0.5s。** 将仿真体复位到约(1.3,1.0,−0.5)m，从实际完全浸没帧出发，用25个0.02s区间、每区间4个子步预测。实录初始竖直速度约0.000845m/s；不是假定静止。重力9.81时，末高度误差0.00050066m、竖直速度误差约0.00120677m/s。只把重力改为运行值9.80、浮力仍保持22.887711N后，末高度误差8.27×10⁻⁶m、末竖直速度误差9.28×10⁻⁵m/s；26个比较节点中的最大高度误差2.24×10⁻⁵m。参数修正解释了主要偏差，余量包含基体近似和仿真积分差异。

教学YAML保留9.81以复现讲义手算；与当前Gazebo比较时复制配置并只改`gravity_mps2: 9.8`，不要联动重算`buoyancy_force_N`。原始数据为`zero_submerged.jsonl`，取188.18–188.68s；可用`zero_compare.yaml`和`zero_g98.yaml`重新计算两组预测。此前浮到水面附近的采集段已排除，不用于恒浮力模型比较。

**四轴有限脉冲。** C1仍用原配置：基线1s、升/保持/降各0.1s、观察1s；surge/roll/pitch无量纲幅值0.6，yaw为0.55，各次均正常FINISHED。记录`thruster_command`源时间和Gazebo真值Odometry；按现有推力曲线、安装符号和分配矩阵重建分配后物理输入估计。平台段分别为0.573025N、0.00573025N·m、0.03930342N·m、0.01251509N·m。它们来自记录的电机命令及静态模型，不称为推力传感器实测。

每轴从同一实录初态重放0.5s，按命令源时间在4ms网格零阶保持，模型子步1；实际Odometry每20ms与对应预测节点比较。输入源时间尚不等于插件实际施力时间，切换处差异需连同执行时序分析。以下是26个节点上误差向量长度的最大值，姿态误差采用两个四元数之间的最小旋转角：

| 输入通道 | 最大位置差[m] | 最大姿态角差[rad] | 最大线速度差[m/s] | 最大角速度差[rad/s] |
|---|---:|---:|---:|---:|
| surge | 6.15×10⁻⁵ | 0.005381 | 0.0001342 | 0.05646 |
| roll | 4.19×10⁻⁵ | 0.004793 | 0.0001115 | 0.05138 |
| pitch | 4.20×10⁻⁵ | 0.005394 | 0.0001114 | 0.05647 |
| yaw | 4.19×10⁻⁵ | 0.004931 | 0.0001107 | 0.05182 |

窗口起点分别为仿真时间825.06、844.68、866.28、886.40s。数据为`{channel}_pulse_odom.jsonl`、`{channel}_pulse_motors.csv`，复算预测用`{channel}_full.yaml`。另在恒定输入平台取0.04–0.06s局部窗口，主要方向末速度差分别约5.59×10⁻⁵m/s、0.001780/0.000811/0.000327rad/s，支持力/矩方向与主要响应量级；此局部检查不能替代完整脉冲的误差表。

**未解决的具体差异。** 完整脉冲四组最大角速度差都主要出现在窗口约0.36s的停桨附近、沿滚转轴。基体模型未显式包含活动桨关节及其瞬态反作用，实际命令施加时刻也未逐物理步记录；这是下一次分解偏差的两个具体方向，目前尚未确认唯一原因。后续模型匹配应补带仿真时间的单桨实际推力/转速与机体角速度记录，再区分执行时序、关节反作用和合成惯量；本批没有改阻尼去拟合这段瞬态，也没有宣称完整预测时域已验收。

本次尝试过C1幅值0.3，其单桨指令0.075落在模型死区内，因此不作为有效非零受力验证；随后按上述已验证幅值重做。初次切换后台节点时有命令源重叠，启动请求被原门控拒绝；退出旧节点并重新记录后才得到四组FINISHED数据。失败尝试原记录保留，与正式对照分开。

当前交付结论：模型/积分数学组件和可复现预测示例已完成；零输入参数偏差已定位，四轴短时对照得到具体误差和停桨开放问题。后续代价/约束教学可以继续，以本批代码作为数值参考；进入联合NMPC仿真验收前继续处理模型匹配，不把本批结果写成控制性能或稳定性证明。

<a id="nmpc-nominal-run"></a>

## 16. 第2批联合 NMPC · 独立 C++ 数值闭环（2026-11-30）

**已在 WSL Ubuntu 24.04 的独立数值被控体完成 300 个周期。** 末两秒水平位置误差最大 2.592 mm，满足本任务的 25 mm 目标。全部周期耗时超过拟定的 50 ms 截止，需在 ROS/Gazebo 执行接入前处理。第1批回答“给定输入将如何运动”，第2批新增“根据反馈选择一列输入、验收、执行第一步、获取新反馈”。这里的实际反馈来自数值被控体，名义组的参数和预测模型相同。第1批在 Gazebo 停桨时观测到的滚转偏差仍见 §15.5。

### 16.1 文件、函数与职责

| 在哪里看 | 哪些计算在这里发生 |
|---|---|
| [第1批模型和积分](src/rov_control_core/src/prediction) | `HippoDynamics::evaluate()` 给瞬时导数，`Rk4Predictor::step()` 推一个区间，`rollout()` 给定输入后推整窗。第2批复用它们构造初猜和独立复核；数值被控体持有自己的预测器 |
| [nmpc_problem.cpp](src/rov_control_core/src/nmpc/nmpc_problem.cpp) | `buildStepFunction()` 构造同一 RK4 映射的可微表达式。`buildProblem()` 一次性建目标与约束，`packParameters()` 每周期填写反馈、上一施加输入、31个参考。每个参考取世界水平位置和速度、wxyz 参考姿态、三轴参考角速度 |
| [ipopt_backend.cpp](src/rov_control_core/src/nmpc/ipopt_backend.cpp) | `create()` 创建 CasADi 的 IPOPT 插件实例。`solve()` 收周期参数及整窗初猜，返回候选向量、目标值、退出状态、迭代数、可用残差和耗时 |
| [nonlinear_mpc.cpp](src/rov_control_core/src/nmpc/nonlinear_mpc.cpp) | `compute()` 调打包、`makeInitialGuess()`、后端和 `validateCandidate()`。只接受收敛并通过物理复算的请求。`commitApplied()` 接执行回执后才更新历史，`reset()` 使旧计划失效。三组公共接口声明在 [nmpc 头文件目录](src/rov_control_core/include/rov_control_core/nmpc) |
| [hippo_nmpc_demo.cpp](src/rov_control_core/examples/hippo_nmpc_demo.cpp) | `loadScenario()` 读配置，`runScenario()` 拿反馈、采参考、调用控制器、分配，再把 `achieved` 交给数值被控体。`printSummary()` 给出保持误差、浸没余量、推力和周期耗时统计。`--trace` 在终端逐周期显示13维预测与反馈、输入、桨力/油门和求解诊断 |
| [闭环 YAML](src/rov_control_core/config/hippo_nmpc_demo.yaml) 与 [示例解析](src/rov_control_core/include/rov_control_core/io/model_yaml.h) | YAML 给任务、尺度、容差、截止模式和被控体阻尼倍率。`readModelParams()` 等从原预测示例提取，两个入口共读原物理字段。第1批原入口复跑得到31状态、480次模型评估 |
| [CMake](src/rov_control_core/CMakeLists.txt) 与 [正式回归用例](src/rov_control_core/test/test_hippo_nmpc.cpp) | `ROV_CORE_BUILD_NMPC=ON` 启用可选库、运行器和 NMPC 正式测试。原 Eigen 核心可独立构建。6项新增用例及原48项通过，共5个 CTest 入口 |

首版实际选择31个13维状态与30个四维输入，共523个标量。初态与段间连续性形成403个等式。用同一分配矩阵反算得到120条缩放前的双边单桨约束。每段4个 RK4 子步、每个子步5个浮心采样，整窗还检查600个浸没余量。控制器可通过 `reset()/commitApplied()` 追溯第一步变化惩罚使用的输入及来源。

### 16.2 复现构建和运行

本机使用 Ubuntu 24.04、GCC 13.3、CMake 3.28.3、Eigen 3.4.0、原生 CasADi 3.7.2、Ubuntu IPOPT 3.11.9（3.11.9-2.3build4），链接顺序版 MUMPS 5.6.2。已有 WSL 用户前缀 `~/.local/opt/casadi-3.7.2`。在 **Ubuntu-24.04 的 Bash 终端**运行下列命令。编译目录放在项目树外。

```bash
cd /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control
cmake -S src/rov_control_core -B /tmp/rov-nmpc-b-nov30 \
  -DCMAKE_BUILD_TYPE=Release -DROV_CORE_WITH_AMENT=OFF \
  -DROV_CORE_BUILD_NMPC=ON -DBUILD_TESTING=ON \
  -DCMAKE_PREFIX_PATH="$HOME/.local/opt/casadi-3.7.2"
cmake --build /tmp/rov-nmpc-b-nov30 -j8
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ctest --test-dir /tmp/rov-nmpc-b-nov30 --output-on-failure
/tmp/rov-nmpc-b-nov30/hippo_nmpc_demo --config src/rov_control_core/config/hippo_nmpc_demo.yaml
```

默认打印第0周期、第90周期及汇总，追加 `--trace` 可读所有周期。更换机器需先提供上述 CasADi/IPOPT 开发库。本次在 Ubuntu 安装 `coinor-libipopt-dev`，从 [CasADi 官方 3.7.2 源码](https://github.com/casadi/casadi/releases/tag/3.7.2) 构建，所用选项如下。以下命令在**已解压的 CasADi 3.7.2 源码目录**中运行。

```bash
cmake -S . -B /tmp/casadi-3.7.2-build -DCMAKE_BUILD_TYPE=Release \
  -DWITH_IPOPT=ON -DWITH_EXAMPLES=OFF -DWITH_BUILD_REQUIRED=OFF \
  -DCMAKE_INSTALL_PREFIX="$HOME/.local/opt/casadi-3.7.2"
cmake --build /tmp/casadi-3.7.2-build -j8
cmake --install /tmp/casadi-3.7.2-build
```

本机也验证了 Jazzy ament 可选目标的构建、安装和可执行入口发现。数值实验本身直接运行上面的 C++ 程序。独立用户前缀用于已安装的 ament 程序时，运行环境的库搜索路径需包含该前缀的 `lib`。

### 16.3 从手算到闭环的实测

| 核验项 | 本次结果 |
|---|---|
| 固定前向8 N，目标滚转0.040 N·m | IPOPT 最优滚转 0.0255839999994 N·m。四桨为 (1.3604, 2.6396, 1.3604, 2.6396) N，与手算活跃边界一致 |
| 两步无量纲二次题 | 无界解 (0.6, 0.2)，有界解 (0.39999999999, 0.29999999997)。首步被限制后第二步也改变 |
| 数值一致性与拒绝路径 | 零输入、四轴脉冲和耦合近边界点的符号/Eigen 单步及浸没余量对照通过。13个状态和4个输入方向的导数通过中心差分对照。另验证历史输入、终端参考、四元数跳号、单桨越界、非有限值、过期命令、复位及超期 |
| 名义工况 | 世界初值 (2,2,−0.5) m，滚转 +5°、俯仰 −5°、偏航0°，线/角速度与上一输入全零。目标为向世界左前平移 (0.40,0.15) m，参考航向约20.56°。12 s 五次时间律加3 s 保持；预测时域1.5 s，采样0.05 s。权重、重力9.80 m/s²、独立浮力22.887711 N等见 YAML 和第1批模型配置 |
| 末2 s 每个反馈点（含终点） | 最大水平位置误差 0.002592225 m（要求≤0.025），最大水平速度 0.0000124761 m/s（要求≤0.015）。滚转、俯仰、偏航最大绝对误差分别 0.000827°、0.000096°、0.000622°（各要求≤3°） |
| 执行和模型域 | 完成300次。整窗最大需求0.598152 N/桨（上限2.6396 N），最小预测浮心浸没余量0.154499 m。最终世界位置 (2.400905, 2.147571, −0.285356) m，机体原点上浮约0.215 m。本任务只监测深度 |
| 提交截止试验 | 同一配置只把 `enforce_deadline` 改为 true，首周期在提交前测得162.71 ms，超过50 ms，拒绝第一步并停试，进程返回1 |

最后一次 Release 离线名义运行中，参考采样到提交第一步的耗时如下，单位 ms。用同一单调时钟测量，包含首次冷启动；每一行单独计算分位数。终端输出与数值被控体推进位于计时区间之后。

| 计时区间 | 中位数 | 95分位 | 最大值 |
|---|---:|---:|---:|
| 准备参考、参数与初猜 | 0.042 | 0.050 | 0.400 |
| IPOPT 后端调用 | 104.068 | 187.995 | 483.887 |
| 复核与分配等其余执行前工作 | 0.042 | 0.050 | 0.293 |
| 整个提交周期 | **104.149** | **188.076** | **483.970** |

300/300 次超过50 ms。当前主要耗时在求解调用。离线试验按逻辑时间推进，因此可同时观测到跟踪验收通过与实时截止未满足。第8轮先按单项变化对照轨迹，时序改进同样需复测提交耗时。

### 16.4 跟读实际第90个编号周期（任务时刻4.50 s）

| 顺序 | 函数和实际数据 |
|---|---|
| 1 | `runScenario()` 取世界位置 (2.110856, 2.038884, −0.436454) m。`sampleHorizon()` 产生31个参考，本时刻水平参考 (2.110083, 2.041281) m，6.00 s 的窗末参考 (2.20, 2.075) m |
| 2 | `packParameters()` 填入上次施加 (0.339018, 0.00006493, 0.00121795, −0.00001361)。`makeInitialGuess()` 平移上次已执行计划，从本次反馈重推状态。四输入依次为机体前向力[N]和滚转、俯仰、偏航力矩[N·m] |
| 3 | `IpoptBackend::solve()` 迭代3次，返回 `Solve_Succeeded`，目标值0.292947，原始残差约8.88×10⁻¹⁶，对偶残差约3.05×10⁻⁸。`validateCandidate()` 全窗复核通过后，第一步请求为 (0.341140, 0.00006088, 0.00124067, −0.00001289) |
| 4 | `allocate()` 给四桨 (0.088332, 0.091282, 0.079194, 0.082332) N，缩放系数1，分配后合力/矩与请求一致。`plant.step()` 只用这一组推进至4.55 s。`commitApplied()` 更新执行历史 |
| 5 | 上一窗第一步预测与新反馈的世界位置在显示精度内同为 (2.113618, 2.039911, −0.435732) m。名义组的被控体和控制器使用相同物理参数。本周期求解100.607 ms，提交前合计100.693 ms。下一周期读取被控体产生的新反馈 |

本轮清理了 `ROV_Control` 内可再生成的 CTest 结果、colcon 测试日志与链接、测试二进制/对象和旧试验进程号。保留可执行回归的正式 C++ 源码、实验原始记录与 §10 的历史验收证据。第8轮的实测对照见下节。

<a id="nmpc-round8"></a>

### 16.5 第8轮 · 用单项变化诊断闭环（2026-11-30）

同一份 Release 可执行文件依次跑五组，每组从 §16.3 的初态重新开始，独立运行 300 个 50 ms 逻辑周期。名义组在本轮重跑。每个变体都从名义配置只改一行，名义 YAML 保持原值。完全浸没检查、四个积分子步、参考轨迹、验收阈值与 §16.2 的线程数一致。为比较整段轨迹，五组都用离线模式，逐周期计实际提交前耗时。

本轮复用第2批程序，目的是分别观察模型失配、推进器硬边界、代价权重和预测时域怎样改变结果，没有新增控制功能。运算在本机 Windows 的 WSL Ubuntu 24.04 中执行，使用 CPU；本机处理器核查为 Intel Core Ultra 9 285K。求解链接顺序版 MUMPS，并设置 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1`，未使用 RTX 5080 或树莓派算力。

**50 ms 的含义和超期处理。** 五组均为 `enforce_deadline: false`，达到或超过50 ms只计数，不因超期丢弃结果。`hippo_nmpc_demo.cpp::runScenario()` 先等待求解和检查完成，再调用 `plant.step()` 将数值被控体推进0.05 s；求解期间被控体不前进。例如计算用104 ms，随后仍只推进50 ms的模拟时间。300步覆盖15 s模拟时间，实际运行时间更长。因此表中的跟踪误差没有计入真实机器人在等待求解期间继续运动的影响。`cpu_budget_s: 3.0` 对应 IPOPT 内部 CPU 时间上限，与50 ms提交截止是两个设置。将 `enforce_deadline` 设为 true 时，程序在提交前拒绝超期结果并结束本次试验，已有首周期拒绝记录见 §16.3；当前运行器没有实现超期后继续控制的回退策略。

| 相对名义组的唯一改动 | 全程水平位置误差 RMS [mm] | 末2 s 最大水平误差 [mm] | 整窗最大单桨需求 [N] | 提交耗时中位数 / 95分位 / 最大 [ms] | 达到或超过50 ms |
|---|---:|---:|---:|---:|---:|
| 名义，前向阻尼5.39 N·s/m，桨指令上限0.40，30段 | 2.343 | 2.592 | 0.598152 | 103.79 / 184.96 / 476.89 | 300/300 |
| 仅被控体前向阻尼乘1.30，控制器仍用5.39 | 4.374 | 2.658 | 0.598152 | 128.73 / 158.90 / 316.81 | 300/300 |
| 单桨指令上限0.40→0.18，优化器与分配器共用 | 2.906 | 3.147 | 0.388153 | 103.40 / 158.43 / 255.79 | 300/300 |
| 偏航力矩变化权重1→4，其余三项仍为1 | 2.381 | 2.635 | 0.619836 | 103.94 / 186.25 / 300.26 | 300/300 |
| 预测段数30→10，采样间隔仍为0.05 s | 9.479 | 11.323 | 0.586436 | 40.39 / 62.29 / 156.05 | 62/300 |

RMS 为均方根。每个周期取同一任务时刻的世界水平反馈与参考，算两者之间的距离，平方后对 300 个周期取平均再开方（0 至 14.95 s）。末2 s 指标使用被控体推进后的反馈，含15.00 s 终点。五组都完成300次求解与执行并通过 §16.3 的位置、速度与姿态验收，所有已执行步的分配比例均为1。表中耗时来自各组单次运行。

**同一周期看出模型失配。** 在任务 4.50 s，下面的预测和反馈都指向 4.55 s。前向速度取状态向量中机体系线速度的第一个分量。请求力取本步、沿机体前向；两组都用该组分配后的输入推进被控体。

| 4.50 s 作计划 | 起点前向速度 [m/s] | 前向请求 [N] | 下一步预测 [m/s] | 下一步反馈 [m/s] | 预测减反馈 [mm/s] |
|---|---:|---:|---:|---:|---:|
| 名义 | 0.058673 | 0.341140 | 0.059185 | 0.059185 | 0（日志精度内） |
| 仅被控体阻尼 +30% | 0.057303 | 0.427273 | 0.059726 | 0.057824 | +1.902 |

阻尼组的被控体实际系数为 7.007 N·s/m。按该组起点速度估算，它比预测模型多承受约 (7.007−5.39)×0.057303 = 0.093 N 的反向力，因此前向速度预测偏高。4.55 s 读取较慢的新反馈后，下一次求解给出 0.430210 N。整次运行中，一步前向速度的“预测减反馈”均方根为 1.246 mm/s。留意这种诊断与打靶复核的区别：复核使用控制器自己的名义模型，一条计划可以满足它的动力学等式，同时对被控体的速度有系统偏差。

**同一起点看出硬约束和代价惩罚的区别。** 初始反馈和上一施加输入在各组完全相同。名义组第一步的四桨力为 (−0.597109, +0.598152, −0.118981, +0.115044) N。指令上限0.18经现有静态推力曲线折算为每桨 ±0.388153 N。限桨组实际选出的第一步为 (−0.388153, +0.388153, +0.089396, +0.088389) N。0、1号桨到界，2、3号桨也随整条计划重新选择。以距边界不超过 0.000001 N 计，实际执行的第0至4号周期各有桨到界，此后295周期均有余量。五次到界都发生在分配比例1时，能从日志区分“优化已考虑硬界”和“分配器事后缩放”。

单独将偏航力矩变化权重改为4时，相同大小的偏航力矩改变量在代价中计为原来的4倍。首步从零开始，偏航力矩由名义组 0.065931 降至 0.050396 N·m。到 0.50 s，偏航误差由 12.42° 变为 12.57°。这一权重调的是每步偏航动作的平滑程度，整窗单桨峰值仍从 0.598152 升至 0.619836 N。

当前没有引入松弛变量的软约束。`nmpc_problem.cpp::buildProblem()` 的决策向量只含预测状态和输入；`trackingCost()` 与 `cost += ...` 构造跟踪、输入幅值、输入变化和终端代价，`constrain(...)` 构造初态、动力学、单桨范围与浸没硬约束。学习路线 §0.15 的误差带加松弛量是教学例子，未进入实现；2.5 cm仍是闭环末段验收指标。增大变化权重属于调节代价，不会生成允许放宽的变化率上限。

**短时域的取舍。** 只改预测段数把前视从1.50 s缩到0.50 s。逻辑时间节点仍按0.05 s间隔排列，单次求解的时间预算相同；实际求解耗时由表中计时给出。末段精度下降，95分位耗时仍超过50 ms。进入第9轮时保留30段作为名义比较基准，短时域作为测时对照。两种结果均需在接执行前按总耗时和有效期处理超期。

**复现。** 在 WSL Ubuntu 24.04 Bash 的 `ROV_Control` 目录运行。完整参数来自原 YAML，每组使用同一个临时构建与模型文件，退出子 shell 时清理。命令默认显示概要，在程序命令末尾加 `--trace` 可逐周期查看上表数据。位置单位 m，机体前向力 N，三轴力矩 N·m。

```bash
(
  set -eu
  cfg=src/rov_control_core/config
  trial=$(mktemp -d /tmp/rov-r8.XXXXXXXX)
  trap 'rm -rf -- "$trial"' EXIT
  cp "$cfg/hippo_prediction_demo.yaml" "$trial/"
  cp "$cfg/hippo_nmpc_demo.yaml" "$trial/nominal.yaml"
  sed 's/^plant_surge_damping_factor: 1.0$/plant_surge_damping_factor: 1.3/' "$trial/nominal.yaml" > "$trial/damping.yaml"
  sed 's/^max_thruster_command: 0.4$/max_thruster_command: 0.18/' "$trial/nominal.yaml" > "$trial/limit.yaml"
  sed 's/^change_weight: \[1, 1, 1, 1\]$/change_weight: [1, 1, 1, 4]/' "$trial/nominal.yaml" > "$trial/smooth.yaml"
  sed 's/^horizon: 30$/horizon: 10/' "$trial/nominal.yaml" > "$trial/short.yaml"
  cmake -S src/rov_control_core -B "$trial/build" -DCMAKE_BUILD_TYPE=Release \
    -DROV_CORE_WITH_AMENT=OFF -DROV_CORE_BUILD_NMPC=ON -DBUILD_TESTING=OFF \
    -DROV_CORE_BUILD_PREDICTION_DEMO=OFF -DCMAKE_PREFIX_PATH="$HOME/.local/opt/casadi-3.7.2"
  cmake --build "$trial/build" --target hippo_nmpc_demo -j8
  export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
  for case_name in nominal damping limit smooth short; do
    echo "$case_name"
    "$trial/build/hippo_nmpc_demo" --config "$trial/$case_name.yaml"
  done
)
```

<a id="nmpc-ros-implementation"></a>

## 17. 第3批NMPC：执行时序、后台求解与ROS接入（2026-12-02）

本批经用户“开始执行”确认，按总体设计§7.5实现。**本节§17.1–17.5记录12-02批次；当前可见Gazebo输出及操作见§17.7。** 12-02完成构建、正式回归、带等待的数值闭环、真实Gazebo只算和停止联调，当时20Hz预算和Gazebo控制闭环尚未通过验收。该批配置为13状态、四输入、0.05s×30段、每段4个RK4子步；目标、权重、动力学等式及单桨硬约束沿用第2批，未新增松弛变量软约束。

### 17.1 三批代码分别解决什么

| 批次 | 问题 | 主要接口 |
|---|---|---|
| 第1批：运动预测 | 已知当前状态和输入，接下来如何运动？ | `packState → HippoDynamics::evaluate → Rk4Predictor::step/rollout` |
| 第2批：选择输入 | 哪一串输入满足模型和限制，同时使跟踪、用力、变化率的总代价更小？ | `buildProblem → IpoptBackend::solve → NonlinearMpc::compute`，整窗复核后得到候选第一步 |
| 第3批：执行管理 | 机器人在计算期间继续运动，这份候选何时能执行？停止是否会被求解阻塞？ | `predictAtApplyTime → NmpcWorker → acceptResult → publishCommand → commitApplied` |

第3批复用状态适配、home、直线路径、五次参考、13维模型、RK4、NMPC与Hippo分配器。新节点代替原PD节点取得发布权；两个控制节点不可同时启动。外部USTROV仅作为已安装的仿真依赖，源文件未修改。本入口只接受`use_sim_time=true`。

```text
ROS单线程：Odometry → onOdometry → 最新RobotState/源时间
                                   │
home目标 → onGoal → 固定轨迹         │     已发布时间＋分配后输入估计
                                   └──────────────┬───────────────┘
                                     makeJob / predictAtApplyTime
                                                 ↓
                                 NmpcJob：执行起点＋31参考＋任务/周期
                                                 ↓ 单槽信箱
后台单线程：                    reset/发布回执 → compute → NmpcReply
                                                 ↓ 单槽信箱
ROS单线程：                     acceptResult：结果、耗时、分配检查
                                                 ↓ 提前返回先等待
                  publishCommand：同一时刻的起点偏差＋编号＋有效期检查
                                                 ↓
                  sendMotors → Gazebo桥 → 新反馈
                       └→ recordInput → acknowledge → 后台commitApplied
```

这里的ROS线程负责执行许可；后台线程只拥有一个`NonlinearMpc`对象。线程分离使状态/停止回调能继续工作，求解时间仍由真实CPU计算决定。

### 17.2 文件与函数级读法

以下路径相对于本目录。新增`.h/.cpp`和正式测试沿用中文注释与现有排版。参数在启动时读取，运行中修改被拒绝，需停止后重启。

下面的31节点、50ms周期、45ms预算和70ms预测跨度是第3批原始配置的读码案例。2026-12-03可见Gazebo任务配置改为16节点、100ms周期、90ms预算和120ms预测跨度；函数本身按配置工作，当前操作及完整参数见§17.7。

| 文件 | 主要改动 |
|---|---|
| [execution_timing.h](src/rov_control_core/include/rov_control_core/nmpc/execution_timing.h)、[execution_timing.cpp](src/rov_control_core/src/nmpc/execution_timing.cpp) | 普通C++时间对齐和提交检查，无ROS对象、线程或内部历史 |
| [nmpc_worker.h](src/rov_control_ros/include/rov_control_ros/nmpc_worker.h)、[nmpc_worker.cpp](src/rov_control_ros/src/nmpc_worker.cpp) | 独立求解线程、单槽任务/结果/回执、停止代号 |
| [nmpc_node.h](src/rov_control_ros/include/rov_control_ros/nmpc_node.h)、[nmpc_node.cpp](src/rov_control_ros/src/nmpc_node.cpp) | ROS状态/目标/时钟、输出权、发布时间、运行检查、服务和显示 |
| [nmpc_parameters.cpp](src/rov_control_ros/src/nmpc_parameters.cpp)、[nmpc_main.cpp](src/rov_control_ros/src/nmpc_main.cpp) | 固定配置读取校验；单线程executor；退出时先归零再等后台结束 |
| [ipopt_backend.cpp](src/rov_control_core/src/nmpc/ipopt_backend.cpp)、[nmpc_problem.h](src/rov_control_core/include/rov_control_core/nmpc/nmpc_problem.h) | 可选`expand_functions`、函数求值/导数耗时统计；缺失统计用可选值，不伪造0 |
| [hippo_nmpc_demo.cpp](src/rov_control_core/examples/hippo_nmpc_demo.cpp)、[数值配置](src/rov_control_core/config/hippo_nmpc_demo.yaml) | 增加`runScheduledScenario()`、初始化/周期/峰值内存记录，原数值模式继续可用 |
| [model_yaml.h](src/rov_control_core/include/rov_control_core/io/model_yaml.h) | 从原示例头移到公共IO头，两个示例及ROS入口共用解析；消费者显式链接yaml-cpp，基础数学库不读文件 |
| [ROS配置](src/rov_bringup/config/hippo_nmpc.yaml)、[nmpc.launch](src/rov_bringup/launch/nmpc.launch)、[hippo_nmpc.launch](src/rov_bringup/launch/hippo_nmpc.launch)、[RViz](src/rov_bringup/rviz/nmpc.rviz) | 默认只算；XML入口复用外部Gazebo/spawn，不启动PD或mixer；显示参考、反馈、预测 |
| core/ros的CMake和ros/package.xml | 可选`ROV_CORE_BUILD_NMPC`、`ROV_ROS_BUILD_NMPC`；链接yaml-cpp/Threads，导出NMPC库；安装程序保留CasADi动态库路径 |
| [执行数学测试](src/rov_control_core/test/test_nmpc_execution.cpp)、[节点测试](src/rov_control_ros/test/test_nmpc_node.cpp)、[后端回归](src/rov_control_core/test/test_hippo_nmpc.cpp) | 保留正式源码；覆盖时间分段、发布门槛、取消、失败、停止、只算和表达式一致性 |

**初始化调用。** `main()`创建`NmpcNode`；构造函数依次调用`loadNmpcConfig()`、`HippoDynamics::create()`、`NonlinearMpc::create()`。后者通过第2批接口建立符号图和IPOPT对象。`NmpcWorker::operationsFor()`把同一个控制器的compute/reset/commit包装为三个调用入口，由后台串行使用。然后建立状态适配、订阅、服务、诊断和5ms墙钟定时器。配置文件、符号图和求解器不在每个控制周期重新创建。

**反馈与目标。** `onOdometry(message)`调用`StateAdapter::convert()`，成功才保存`RobotState`和接收墙钟；源时间保留在state中。第一份有效反馈建立固定home并广播TF。`onGoal(message)`检查home坐标、水平目标、状态与命令源，调用`LinePathPlanner::plan()`和`QuinticTrajectory::create()`；成功才更换任务号和轨迹。执行模式先发零命令，等待零命令之后的新反馈；影子模式仅记录零输入假设。活动中不同目标被拒绝，同目标不重启。

**优化输入。** `makeJob(apply_stamp_ns)`从当前缓存复制快照，`packState()`把世界线速度转为机体线速度，得到13维状态；`predictAtApplyTime()`从反馈源时间积分到计划发布时刻；`sampleHorizon()`按该时刻相对任务起点的时间采31个参考。`NmpcJob`保存原反馈、执行起点估计、源/执行时间、任务/周期以及steady计时起点。入信箱后后台不再读取ROS缓存。

**时间对齐内部。** `predictAtApplyTime(model, feedback, source_time, history, target_time, max_span, max_step)`返回`PredictionStep`，包括13维状态、模型域余量和调用数。先检查历史覆盖源时间、记录递增、输入有限、四元数和完全浸没域，再沿输入变化时刻分段调用RK4。默认总跨度最多70ms，每积分子步不超过12.5ms。例如正式测试中的1kg理想物体，前20ms施加1N、后30ms施加3N，末速度0.11m/s、位移0.00215m，检验的是切段是否正确，不能把整个50ms都当成3N。

**后台求解。** `submit(job)`只接受当前任务且信箱空闲的快照；`run()`先处理reset，再处理发布回执，再调用`compute()`。求解期间不持信箱锁，主线程仍可接收反馈与取消。`takeResult()`一次取走候选。`reset(task, input, source)`立即更新代号并清空待发结果；正在运行的IPOPT不被强制中断，返回时若代号已变就丢弃。只算任务每次明确以零输入假设冷启动，不把上一次影子计划当成执行历史。

**候选接收。** `acceptResult(reply)`先检查任务/周期。执行模式要求核心整窗复核成功，再通过`HippoAllocator::allocate()`得到四桨力、8槽油门和合力矩估计；准备、求解、复核、分配及主线程接收所用墙钟合计必须小于45ms。通过后仅保存`candidate_`，还不发布。只算模式显示候选并记录耗时，随后请求下一份最新快照，始终不创建电机发布者。

**边界发布。** `onTimer()`每5ms墙钟检查一次，控制边界仍每50ms仿真时间一次。`publishCommand()`把候选执行起点和最新反馈分别用旧输入推到同一个检查时刻，再交给`checkSubmission()`比较任务/周期、耗时、迟到、位置/姿态/速度偏差和分配缩放。默认起点误差门槛为0.01m、3°、0.02m/s、0.1rad/s；发布最多允许5ms调度迟到。发送前再读一次时钟，防止检查过程中越过窗口。

**历史提交。** 通过后严格按`sendMotors → recordInput → acknowledge`顺序执行。`recordInput`保存真实调用发布的时间和`allocation.achieved`，来源标明“分配后施加估计、无推进器接收回执”；后台收到`PublishReceipt`才调用`commitApplied()`。这一步更新下一次首步变化率惩罚的历史输入以及热启动计划。尚未发送、超期或取消的候选不能提交。后台处理回执后才计算下一任务。

**运行/停止。** `checkState()`检查源年龄20ms、接收/时钟停滞250ms、活动盒、停试高度及运动限制；`checkGraph()`拒绝其他命令发布者。`stopOutput()`使任务失效，执行模式发零并补发0.5s；故障锁存首因。`onReset()`要求归零和后台旧任务结束，清状态/时间历史而保留home；复位不自动恢复旧目标。`prepareShutdown()`先归零，主循环再处理650ms发送/回调，然后析构后台。停止不需要等待一次长求解结束。

**显示和日志。** `publishDisplay()`每100ms发布参考路径、实际反馈路径和求解器预测路径；每个点保持自己的源/预测时间。`publishDiagnostics()`同时提供状态、任务号、周期号、IPOPT迭代数、耗时、拒绝数及输入来源。字段含义：`request_Fx_Mxyz`是候选请求；`candidate_allocated_Fx_Mxyz`是该候选分配后的合力矩；`estimated_applied_Fx_Mxyz`只从已经发布的历史取值。在只算模式下前两者可非零，最后一项仍是标注为假设的零输入。

### 17.3 一次实际运行的数据流

以下来自本轮`scheduled_execution=true, enforce_deadline=false`的名义数值运行，单位位置m、前向力N、三力矩N·m。该模式用于检验时间与历史衔接；它没有实时执行许可。

| 数据 | 周期90的实测记录 |
|---|---|
| 反馈源绝对时间 | 4.50s |
| 源反馈世界位置 | (2.108130108, 2.037836438, −0.4365190671) |
| 等待期间的已施加输入 | (0.3390348218, 0.00004119552336, 0.001235418844, −0.00001346844237) |
| 新计划执行绝对时间 | 4.55s |
| `predictAtApplyTime`的执行起点位置估计 | (2.110867262, 2.038853680, −0.4357973567) |
| NMPC请求经分配得到的新输入估计 | (0.3411559403, 0.00003854000775, 0.001257221872, −0.00001274872557) |
| 本次计算墙钟 | 99.437798ms，超过45ms预算 |

任务时间从首个新命令计划发布的0.05s起算。因此本例4.55s的执行起点对应参考相对时间4.50s，31个参考覆盖任务时间4.50–6.00s，绝对时间4.55–6.05s。参考、预测和实际反馈必须按同一时间比较。

运行器在旧输入下把数值被控体推进到4.55s，其反馈位置与执行起点预测一致；这里控制模型与被控体相同。新输入用于后续区间，`commitApplied()`把它交给下一周期的变化率项。这个完整调用链在离线数学模式中通过了，但99.44ms的候选在ROS执行模式下会被拒绝。启用真实45ms截止检查的单独运行在第0周期即拒绝，见下一节。

### 17.4 实际验证结果与结论

**环境与构建。** 本机Intel Core Ultra 9 285K，Windows上的WSL Ubuntu24.04，ROS2 Jazzy，GCC13.3，CasADi3.7.2/IPOPT3.11.9、sequential MUMPS；OPENBLAS/OMP线程均设1。使用本机CPU，无GPU或远程算力。Release下core/ros/bringup构建通过，安装入口已实跑；首次安装运行发现CasADi库路径缺失，已用目标安装RPATH修复。三个包的构建、install、log均放唯一/tmp目录。

**正式测试。** 核心6个CTest入口共59项、ROS6个入口共46项，最终全部通过；其中本批新增15项（展开一致性1、执行时序4、worker/节点10）。不包含未启用的PX4电机测试。覆盖：目标/约束/梯度/雅可比展开一致；分段输入积分；38ms通过、104ms拒绝；停止后旧结果作废；求解失败/NaN/错误任务/分配缩放拒绝；求解中停止仍响应；反馈或时钟停滞、时钟倒退、多命令源；只算无电机publisher且无执行提交。ROS测试使用明确标注的伪求解器和消息接收器；180ms求解阻塞时，停止响应和收到零命令均在40ms测试窗口内。测试夹具已先同步`/clock`再送Odometry，消除不同DDS通道乱序导致的偶发“未来2ms状态”，运行节点仍拒绝未来状态。

**保持同一问题的求值模式比较。** 两组各300周期，都是原数值模式，不施加实时截止。跟踪误差及最终状态一致到本次打印精度。

| 模式 | 初始化 | 周期耗时中位数 / 95分位 / 最大 | 峰值RSS | ≥50ms |
|---|---:|---:|---:|---:|
| 原模式 | 111.7ms | 105.03 / 187.58 / 477.88ms | 58.45MiB | 300/300 |
| CasADi表达式展开 | 2157.4ms | 100.67 / 179.46 / 420.48ms | 779.82MiB | 300/300 |

展开只略微缩短周期，初始化与内存代价明显增大，未达到45ms，默认`expand_functions=false`。原模式周期90中，约100.85ms的IPOPT调用里，约束雅可比求值21.87ms、拉格朗日函数Hessian求值62.83ms；这些来自后端实际提供的函数统计。它支持下一步优先研究导数求值加速；未被这些统计覆盖的时间不能直接全部归为线性分解。进一步编译求值/JIT、改变Hessian策略、acados或周期调整需要下一项函数设计，本批没有擅自改算法或缩短时域。

**带等待数值闭环。** `scheduled_execution=true`新增一周期旧输入等待。关闭截止时300周期完成，最终绝对时间15.05s/任务时间15s；末2s最大水平误差2.624mm、水平速度0.000012474m/s，滚转/俯仰/偏航误差最大分别0.000837/0.0000952/0.000629°，通过原验收阈值。最小浸没余量0.153847m。周期中位数105.79ms，300/300超过45ms。**开启截止时第0周期实测163.83ms被拒绝，该候选执行0次**；数值被控体先在旧输入下推进到0.045s截止，再归零，程序按未完成任务返回失败。

**真实Gazebo只算。** 采用隔离ROS域143和独立Gazebo分区，headless启动原Hippo。该启动使用外部默认(1.3,1.0,−0.5)m、航向约90°，不同于数值例子的(2,2,−0.5)m和±5°初始姿态；收到目标时记录实际反馈。最终复核的诊断累计36次候选，36次超过45ms，执行0次。输入home(0.40,0.15)m目标后，收到真实Odometry、IPOPT成功结果及诊断，`thruster_command`发布者0、订阅者1，发布步数0，停止服务成功。观察到只算期间机器人零推力被动上浮，预测路径只是候选。已验证消息/模型/求解/诊断接通；本批未开启Gazebo电机输出，因而没有Gazebo NMPC跟踪成绩。RViz配置及launch解析通过，本轮headless未验收桌面显示效果。

### 17.5 构建、运行和查看

本节保留第3批只算联调方法。日常可见闭环请使用§17.7的两阶段启动，避免机器人在JIT初始化期间无控制上浮。

在本机WSL Ubuntu24.04 Bash执行；使用已经安装的USTROV underlay和CasADi。其他机器按实际路径替换这两个前缀。下列子shell把构建和运行日志放/tmp，退出前先停止launch，再按解析后的精确路径清理。

```bash
(
  set -e
  cd /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control
  source /opt/ros/jazzy/setup.bash
  source /home/twangdd/rov_sim/USTROV/ustrov_ws/install/setup.bash
  trial=$(mktemp -d /tmp/rov-nmpc-run.XXXXXXXX)
  cleanup() {
    resolved=$(realpath -- "$trial")
    case "$resolved" in
      /tmp/rov-nmpc-run.*) rm -rf -- "$resolved" ;;
      *) echo "路径检查失败，保留产物: $resolved" ;;
    esac
  }
  trap cleanup EXIT
  export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
  export ROS_DOMAIN_ID=143 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  export ROS_LOG_DIR="$trial/ros-log" GZ_PARTITION="rov_nmpc_$(basename "$trial")"
  colcon --log-base "$trial/log" build \
    --base-paths src/rov_control_core src/rov_control_ros src/rov_bringup \
    --packages-select rov_control_core rov_control_ros rov_bringup \
    --build-base "$trial/build" --install-base "$trial/install" --parallel-workers 2 \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
      -DROV_CORE_BUILD_NMPC=ON -DROV_ROS_BUILD_NMPC=ON \
      -DCMAKE_PREFIX_PATH="$HOME/.local/opt/casadi-3.7.2"
  source "$trial/install/setup.bash"
  ctest --test-dir "$trial/build/rov_control_core" --output-on-failure
  ctest --test-dir "$trial/build/rov_control_ros" --output-on-failure
  ros2 launch rov_bringup hippo_nmpc.launch \
    start_gui:=true start_rviz:=true shadow_mode:=true
)
```

上述launch运行时，第二个WSL终端发送目标、查看诊断/命令源并停止。只算测试使用同一ROS域；这里不需要新包的install，因为使用标准目标/服务及已有USTROV消息。

```bash
source /opt/ros/jazzy/setup.bash
source /home/twangdd/rov_sim/USTROV/ustrov_ws/install/setup.bash
export ROS_DOMAIN_ID=143 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic pub --once /uuv00/goal geometry_msgs/msg/PointStamped \
  '{header: {frame_id: uuv00/home}, point: {x: 0.40, y: 0.15, z: 0.0}}'
ros2 topic echo /uuv00/nmpc/diagnostics --once
ros2 topic info /uuv00/thruster_command
ros2 service call /uuv00/nmpc/stop std_srvs/srv/Trigger '{}'
```

有桌面时把第一终端`start_rviz`设true；颜色为参考绿、反馈黄、预测蓝。要复现带等待数值模式，在同一构建子shell中、启动launch之前复制原模型YAML和NMPC YAML到`$trial`，设置`scheduled_execution: true`，再运行`ros2 run rov_control_core hippo_nmpc_demo --config "$trial/scheduled.yaml" --trace`。`enforce_deadline: false`用于数学闭环，设true用于验证超期拒绝；后者当前预期返回失败。所有权重/模型/边界沿用§16配置，不能把关闭截止的通过结果当作实时通过。

本轮临时构建、安装、性能日志、Gazebo日志及7份Windows临时执行脚本已清理，删除约103MiB任务产物；自建Gazebo/节点已退出，隔离域ROS CLI守护进程已停止。工程根目录没有残留build/install目录，原有实验记录保持原状，保留上表正式测试源码。12-03用户随后确认实施[总体设计§7.6](docs/PATH_TRACKING_DESIGN.md#nmpc-jit-design)的编译求值对照，见下节；本节原/展开及Gazebo只算记录保留为前一批证据。

<a id="nmpc-jit-implementation"></a>

### 17.6 编译求值：改动、运行与任务结果（2026-12-03）

**本批在工程中做什么。** 第1批提供模型与积分，第2批提供优化和数值闭环，第3批提供ROS执行管理。本次是第3批的性能补充：让IPOPT在迭代中更快算出同一目标、约束及导数，以争取在下一执行时刻前完成计划。13状态、四输入`[Fx,Mx,My,Mz]`、30段×50ms、每段4个RK4子步、权重、约束和精确Hessian均保持原值。默认`jit_functions=false`，按配置选择开启；`expand_functions=false`。

**文件与函数。** 路径均相对`src/`；原控制周期不增加编译工作。

| 文件/函数 | 输入→输出与职责 |
|---|---|
| core的`nmpc_problem.h::NmpcConfig` | 新增启动固定的`jit_functions`及`jit_working_directory`，不含在线控制历史 |
| core的`ipopt_backend.h/.cpp::makeBackendOptions()` | 配置→CasADi选项或明确错误；保留IPOPT选项，启用JIT时检查Linux、shell插件、专用目录和当前目录一致，再设置gcc/-O1及卸载清理 |
| 同文件`IpoptBackend::create()` | 固定NLP表达式+配置→持有求解器/动态库的后端；创建过程中生成并编译函数，失败返回初始化错误；`solve()`接口与统计不变 |
| core的`hippo_nmpc_demo.cpp::loadScenario()/runScenario()/runScheduledScenario()/printSummary()`及YAML | 读取开关/目录；分别报告初始化、控制周期、45ms超期数及父/子进程峰值内存；两种运行模式仍各自保留原时序 |
| ROS的`nmpc_parameters.cpp::loadNmpcConfig()`、`nmpc_node.cpp`及bringup YAML | 读取固定参数，启动日志标明JIT；worker、停止、提交检查及执行历史不变 |
| bringup的`nmpc.launch/hippo_nmpc.launch` | 透传`jit_functions/runtime_dir`；仅NMPC节点以专用目录作为cwd，同一路径传给核心；库内部不改变全进程cwd |
| core的`CMakeLists.txt/test_hippo_nmpc.cpp` | 扩展现有正式测试；原/JIT在相同输入下比较目标、约束、梯度、雅可比、拉格朗日Hessian和真实首步解，检查路径/失败/清理 |

初始化调用顺序为`loadScenario/loadNmpcConfig → NonlinearMpc::create → buildStepFunction/buildProblem → IpoptBackend::create → makeBackendOptions → casadi::nlpsol`。最后一步才发生JIT。运行时仍为`反馈及参考 → compute → packParameters/makeInitialGuess → solve → 整窗物理复核 → allocate → 提交检查 → 执行 → commitApplied`。JIT替换的是IPOPT调用函数时的数值执行方式，不改变计划变量、执行第一步或历史输入的来源。

**验证。** Release下core/ros/bringup构建通过，核心62项、ROS46项正式测试共108项通过。N=2的一致性用例采用目标/约束/一二阶导数绝对加相对容差`1e-10 + 1e-9×|原值|`，真实首步请求差及目标差容差`1e-7`，两个控制器都通过物理复核。非零约束乘子让Hessian比较覆盖动力学约束贡献。正常析构和失败构造后，专用目录文件集合不变。另用临时PATH隐藏gcc，实跑安装入口返回2并报告`Compilation failed`，未回退；CasADi提示尚未生成的so无法删除，目录最终只剩两份输入YAML。XML两个新参数解析通过。

**完整30段实测。** 环境沿用§17.4的本机WSL/Intel Core Ultra 9 285K，BLAS/OMP各1线程；两种模式使用独立进程，各完成300个离线数值周期。本轮仅改变函数求值方式。

| 模式 | 初始化 | 周期中位数 / 95分位 / 最大 | ≥45ms | 控制进程峰值RSS |
|---|---:|---:|---:|---:|
| 原图求值 | 120.5ms | 103.878 / 189.924 / 482.291ms | 300/300 | 58.47MiB |
| JIT，固定gcc -O1 | 232.630s | 23.724 / 38.382 / 99.536ms | 3/300 | 82.67MiB |

JIT将中位数缩短约4.38倍，但还有3个周期超出45ms，且这3个也超过50ms。两组末2s最大水平误差均为2.592224926mm，水平速度0.0000124760m/s，滚转/俯仰/偏航误差最大分别0.000827145/0.0000955974/0.000621612°；最终世界位置均为(2.400905278,2.147571058,−0.2853564143)m，以上到打印精度一致。最大单桨需求0.5981515431N，最小浸没余量0.1544992168m，最坏状态缺陷/对应容差为0.0000184983。两组通过原数学任务验收；该离线模式未启用截止拒绝，故300步均实际用于数值被控体。

最初按提案使用-O3，完整问题生成约12MiB C源码后，编译超过14分钟仍未完成，人工结束该编译。随后固定改为-O1并重新通过核心62项测试，没有继续扫描优化标志。-O1的232.630s是完整初始化墙钟；最大编译子进程RSS为1856852KiB（约1.77GiB），单独报告，不加入控制进程的82.67MiB。编译只发生在初始化，当前没有跨进程缓存，重新启动JIT节点会重新编译。

同为周期90、3次IPOPT迭代时，原/JIT的约束雅可比求值为24.728/2.621ms，拉格朗日Hessian求值为63.481/5.046ms，IPOPT整次调用为105.231/21.165ms。这里可以直接看到加速发生在函数和导数求值；求解目标、迭代次数和首步请求保持一致。

**本轮一条实际数据流。** JIT周期90、任务时间4.50s时，`compute()`收到世界位置(2.110856196,2.038884149,−0.4364541199)m及其余姿态/速度，31个参考从4.50s覆盖到6.00s；当前参考XY=(2.110083008,2.041281128)m，窗末为(2.20,2.075)m。`packParameters()`还打包上一施加输入(0.3390178988,0.00006493156501,0.0012179462,−0.00001361209449)，四分量单位依次N、N·m、N·m、N·m，来源为上周期分配后输入。`makeInitialGuess()`移动上次输入计划并重新积分。

`solve()`执行3次IPOPT迭代，耗时21.164541ms，首步请求为(0.3411398703,0.00006087691404,0.001240665674,−0.00001288516774)。`validateCandidate()`逐段复核31个节点及桨力/浸没范围；`allocate()`给出四桨推力(0.08833208752,0.09128200343,0.07919400194,0.08233177743)N，分配后的合力/力矩与请求相同。数值被控体应用50ms，下一世界位置为(2.113617568,2.039910976,−0.4357322853)m，与本例同模型的一步预测一致；`commitApplied()`登记该已用输入，供下一周期变化率项使用。整个周期21.247333ms。此样本来自原数值时序，带一周期等待的运行另记下段，不混用两个执行时刻。

**带等待与截止检查。** 单独启用`scheduled_execution:true, enforce_deadline:true`，仍为原参数/JIT。初始化231.120s；周期0计算35.846672ms，在0.05s边界提交首步。随后成功提交周期0–232共233步。周期233从源时刻11.65s规划11.70s的输入，实际计算56.713219ms，超过45ms预算；运行器在逻辑截止11.695s用旧输入推进至世界位置(2.400776090,2.147488541,−0.3329634935)m后归零，该迟到候选执行0次。程序返回1，15s任务未完成。这是数值事件时间验证，ROS真实调度记录仍见§17.4。

以上JIT对照没有打开Gazebo控制输出：原50ms配置的完整名义比较有3次超期，带等待入口也实际触发停止。该求值对照到此结束。随后已用100ms更新、同样1.5s预测完成可见Gazebo名义闭环及0.40→0.18限桨实验，见§17.7；这属于重新选定采样配置后的任务验证。

**复现JIT数值入口。** 在§17.5构建子shell内、安装环境加载后执行下列命令。模型参数、初值、参考、约束及验收值沿用§16和安装YAML，两个求值模式仅改变JIT开关。首次编译时间计入初始化，后续300个控制周期单独测时。

```bash
mkdir "$trial/jit"
cp "$trial/install/rov_control_core/share/rov_control_core/config/hippo_prediction_demo.yaml" "$trial/jit/"
cp "$trial/install/rov_control_core/share/rov_control_core/config/hippo_nmpc_demo.yaml" "$trial/jit/scenario.yaml"
sed -i -e 's/^jit_functions: false$/jit_functions: true/' \
  -e "s|^jit_working_directory:.*|jit_working_directory: $trial/jit|" "$trial/jit/scenario.yaml"
(
  cd "$trial/jit"
  ros2 run rov_control_core hippo_nmpc_demo --config "$trial/jit/scenario.yaml"
)
```

`scheduled_execution:true`加`enforce_deadline:true`用于下一边界执行和45ms截止检查。启动ROS时使用`jit_functions:=true runtime_dir:="$trial/jit"`，默认继续只算。JIT要求cwd的规范化绝对路径处于`/tmp/rov-nmpc-*`内；从源码目录启动会返回错误，避免生成C/对象/动态库散落项目。正式测试默认使用构建树的`nmpc_runtime`目录，因此整个构建树也应按§17.5放到专用/tmp目录；已有其他构建位置可显式设置`-DROV_NMPC_TEST_WORKDIR=/tmp/rov-nmpc-.../tests`。临时目录归入口所有，进程结束后由§17.5的退出清理删除；正常函数析构也会删除CasADi生成文件。

**清理完成。** 本批唯一`/tmp/rov-nmpc-jit.igaS0frI`目录经真实路径/所有者/进程退出检查后删除，清理约87.5MiB的build/install/生成文件/临时日志；6份Windows临时执行脚本全部删除。被中止GCC的临时汇编文件也已清理，工程目录没有JIT生成文件或新增build/install。正式测试源码保留，既有实验日志和外部依赖保持原状。本轮没有创建CSV或单独阶段报告。

<a id="nmpc-gazebo-use"></a>

### 17.7 可见Gazebo闭环：怎样使用、做成了什么（2026-12-03）

**用途。** 向`/uuv00/goal`发一个相对home的水平目标，NMPC选择机体系`[Fx,Mx,My,Mz]`，通过四推进器让机器人转向、前进和恢复姿态。现在这条链已在可见Gazebo中实际输出并收到运动反馈。实艇可沿用参考生成、优化求解与结果检查的框架，动力学和控制参数按艇重新确定。深度目前只预测/监测，不能把目标`z=0`理解成定深命令。

**本次改了两个运行文件，复用已有C++。** `config/hippo_nmpc.yaml`保存下表配置；`launch/hippo_nmpc.launch`新增`start_simulation`和`start_controller`两个启动开关。先单独完成JIT初始化，再由同一入口启动Gazebo，避免编译时机器人已经自由上浮。此入口直接复用外部world/spawn，不启动mixer或原PD节点；不要同时启动§10的控制入口。配置启动时固定，改YAML后要重启控制器。

| 参数 | 当前Gazebo任务配置 | 对工程的意义 |
|---|---|---|
| 控制更新/预测 | 100ms；15段、16状态节点，共1.5s | 每100ms选一个新命令，观察未来1.5s；13状态、4输入，共268个决策分量 |
| RK4 | 每段8个子步，每子步12.5ms | 保持原50ms/4子步的积分步长 |
| 时效 | 计算预算90ms，边界发布迟到最多10ms，起点预测跨度最多120ms | 与100ms执行周期配套；源状态年龄仍最多20ms |
| 阶段权重 | tracking=[2,2,2,2]；input=[.4,.4,.4,.4]；change=[.5,.5,.5,.5] | 周期翻倍时，近似连续积分的跟踪/用力权重乘2，变化率对应权重除2 |
| 终端 | terminal_weight=.5，乘当前tracking权重 | 保持原终端总权重；这是重新离散后的问题，区别于§17.6“同问题换求值方式” |
| 求解/模型 | CasADi3.7.2＋IPOPT3.11.9，JIT gcc -O1，精确Hessian，13状态Hippo模型 | 模型及尺度见所引用YAML；IPOPT内部cpu_budget_s=3与外部90ms提交截止分别作用 |
| 任务/约束 | 12s运动＋观察到15s；home目标(.40,.15,0)m；单桨指令上限.40，变式.18 | 上限是Hippo无量纲油门，经推力曲线转为优化中的联合可行集合 |

其余质量、惯量、浮力、水阻和推力曲线从`rov_control_core/config/hippo_prediction_demo.yaml`加载；误差尺度、硬约束及运行边界保存在`hippo_nmpc.yaml`，不另维护第二套数值。当前没有松弛变量软约束，跟踪误差通过代价惩罚，单桨/模型域通过硬约束及运行检查处理，详§16.5。

**本机实跑结果。** Intel Core Ultra9 285K、WSL Ubuntu24.04/Jazzy/Gazebo Harmonic，计算用本机CPU，BLAS/OMP各1线程。Gazebo GUI全程可见，物理步长4ms；这些结果来自真实Gazebo Odometry与已发布电机消息。末窗指标取任务13–15s的100份实际反馈；验收沿用水平误差≤25mm、水平速度≤.015m/s、姿态误差≤3°。没有把预测轨迹当实际轨迹。

| 运行 | 实际非零命令数 | 末窗最大水平误差 | 已发布指令最大绝对值 | 结论 |
|---|---:|---:|---:|---|
| 名义，上限.40 | 160 | 2.970mm | .174517 | 完成15s任务观察，未拒绝候选 |
| 上限.18，首次运行 | 145 | 不计作完整任务通过 | .180000 | 周期145截止前无有效结果，归零并作废迟到候选 |
| 上限.18，复跑 | 157 | 2.637mm | .180000 | 同配置完成15s任务观察，无新增拒绝 |

名义/成功复跑的末窗最大水平速度分别为0.0000285/0.0000323m/s，最大滚转角0.03283/0.03541°，俯仰均小于0.001°；限桨复跑按实际参考计算的最大偏航误差0.000616°。名义的目标位置由已知home和目标消息还原，停止后参考路径已清空；限桨复跑在活动期间读取了实际参考路径。两次成功运行的非零指令间隔中位数100ms、范围96–104ms；停止服务返回成功并观察到零命令，未单独测量端到端停止延迟。

诊断抽样去重后，名义157个计划的计算时间中位/95分位/最大为29.991/35.802/54.840ms；成功复跑152个计划为25.039/35.247/49.201ms。诊断不是每个执行周期的完整采样。失败运行中，周期145没有及时结果；日志里的35.236ms属于上一个结果，不能用作该失败周期耗时。复跑保留累计拒绝计数1，前后均为1，即本次无新增拒绝。这个失败保留为时序可靠性待改进的证据。

配置初姿为世界(2,2,−.5)m、roll=5°、pitch=−5°、yaw=0°；实际接收目标前存在无推力运动。名义任务起点为(1.998926,1.999739,−.466577)m、roll/pitch约−.873/−1.821°；限桨成功复跑为(1.998907,1.999764,−.484542)m、roll/pitch约−2.384/−1.866°。因此两次毫米误差的大小不用于声称限桨改善性能。只改变了桨限这一控制配置，但实际任务起点并非完全一致。两次目标世界XY均为(2.4,2.15)m。

**沿这次名义任务读函数。** 目标在仿真时间91.256s接受，首个计划执行边界91.360s。两者是ROS仿真时间；90ms预算使用steady墙钟计时。

1. `onOdometry()`→`StateAdapter::convert()`：缓存实际位置、姿态、速度和源时间；`onGoal()`把home目标转成世界目标，调用`LinePathPlanner::plan()`和`QuinticTrajectory::create()`生成12s参考。
2. `makeJob()`→`packState()`：把反馈打包为13分量，其中世界线速度转到机体系；`predictAtApplyTime()`用已发布输入历史把反馈推到91.360s。`sampleHorizon()`给出16个参考，对应绝对时间91.360–92.860s。此处的起点和未来状态都是预测，来源明确区别于Odometry。
3. `NmpcWorker::submit/run()`→`NonlinearMpc::compute()`→`IpoptBackend::solve()`：后台用该快照、参考及上一次分配后输入求15段四输入计划；模型、CasADi表达式和IPOPT对象在初始化建立，本周期只更新数值。
4. 核心整窗复核后，`acceptResult()`调用`HippoAllocator::allocate()`，得到四桨力和油门；先检查计算时效，再由`onTimer()`/`publishCommand()`在边界比较最新反馈与预测起点。
5. 通过后依次`sendMotors → recordInput → acknowledge → commitApplied`。只有第一步油门发往Gazebo；输入历史记分配后的合力矩估计。推进器插件产生运动，下一份Odometry回到步骤1。发布消息没有推进器接收回执，历史值不是测力传感器读数。

**构建与启动（WSL Ubuntu24.04 Bash，三终端）。** 下列使用本机已有ROS、USTROV和CasADi路径；其他机器替换实际安装前缀。第一个终端构建并启动控制器：

```bash
cd /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control
source /opt/ros/jazzy/setup.bash
source /home/twangdd/rov_sim/USTROV/ustrov_ws/install/setup.bash
trial=$(mktemp -d /tmp/rov-nmpc-user.XXXXXXXX)
mkdir "$trial/runtime"
colcon --log-base "$trial/log" build \
  --base-paths src/rov_control_core src/rov_control_ros src/rov_bringup \
  --packages-select rov_control_core rov_control_ros rov_bringup \
  --build-base "$trial/build" --install-base "$trial/install" --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    -DROV_CORE_BUILD_NMPC=ON -DROV_ROS_BUILD_NMPC=ON \
    -DCMAKE_PREFIX_PATH="$HOME/.local/opt/casadi-3.7.2"
cat > "$trial/session.bash" <<EOF
source /opt/ros/jazzy/setup.bash
source /home/twangdd/rov_sim/USTROV/ustrov_ws/install/setup.bash
source "$trial/install/setup.bash"
export ROV_NMPC_RUN="$trial" ROS_LOG_DIR="$trial/ros-log"
export ROS_DOMAIN_ID=144 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="rov_nmpc_$(basename "$trial")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 QT_QPA_PLATFORM=xcb
EOF
source "$trial/session.bash"
echo "另外两个终端先执行: source $trial/session.bash"
ros2 launch rov_bringup hippo_nmpc.launch \
  start_simulation:=false start_rviz:=true \
  shadow_mode:=false jit_functions:=true runtime_dir:="$trial/runtime"
```

等待控制终端出现`NMPC已初始化 ... N=15 dt=0.100s 计算预算=90.0ms`。JIT会先编译，重启进程会重编；未出现这行之前不要启动运动仿真。第二终端执行上面打印的`source .../session.bash`，然后：

```bash
ros2 launch rov_bringup hippo_nmpc.launch \
  start_controller:=false start_gui:=true
```

第三终端也执行同一`source .../session.bash`，收到Odometry且控制器建立home后发目标：

```bash
ros2 topic echo /uuv00/odometry --once
ros2 topic pub --once /uuv00/goal geometry_msgs/msg/PointStamped \
  '{header: {frame_id: uuv00/home}, point: {x: 0.40, y: 0.15, z: 0.0}}'
ros2 topic echo /uuv00/nmpc/diagnostics --once
# 观察15s任务后停止；也可随时主动停止。
ros2 service call /uuv00/nmpc/stop std_srvs/srv/Trigger '{}'
```

Gazebo看机体实际运动；RViz固定frame为map，显示参考绿、实际反馈黄、预测蓝。停止会清空参考/预测路径，实际轨迹仍保留。诊断重点看state、published_steps、rejected_or_late、compute_ms和首条故障原因。外部spawn的默认位置为(1.3,1.0,−.5)m、yaw约90°，上述相同home目标对应世界XY约(1.15,1.40)m；这是日常启动默认姿态，不是本次测量所用初姿。精确重复本次场景需在发目标前暂停、设定上面的初姿，并重建控制节点home；不要把不同起点的成绩直接比较。

**重试和清理。** 停止后可在Gazebo暂停，保留画面查看。下一次独立实验建议退出两个launch再按顺序重启。此次曾直接reset world，导致运行中生成的池子消失、原状态链不再提供有效反馈；该次没有执行任何命令，恢复时重启了外部spawn/bridge并复位控制器。不要只点world reset后直接沿用旧节点发目标。故障复位服务是`/uuv00/nmpc/reset_fault`，清故障后仍需重新发目标，不自动继续旧任务。

实验结束，先停止控制输出，再Ctrl+C两个launch；确认进程退出后第三终端清理本次临时目录：

```bash
resolved=$(realpath -- "$ROV_NMPC_RUN")
case "$resolved" in
  /tmp/rov-nmpc-user.*) rm -rf -- "$resolved" ;;
  *) echo "路径不属于本次临时目录，保留: $resolved" ;;
esac
```

本轮Release三包构建通过；两个新launch开关的参数解析、关闭两分支的空启动、安装YAML与实跑名义配置逐项一致检查通过。实际实验分开启动了对应控制器与外部仿真；新统一入口的两终端完整流程尚未另跑一遍。C++未变，沿用前批108项正式测试的结果，没有把本次配置检查称为重跑全部测试。

本轮控制节点已归零退出，实验结论写入本节并保留一张可视化图。专属`/tmp/rov-nmpc-visible.MiW8N97a`的build/install/JIT/日志已删除（运行结束前约75MiB，正常析构移除JIT后余约60MiB整体清理），15份Windows辅助脚本已删除，项目根目录没有新增build/install。Gazebo窗口暂停保留，其约144KiB运行目录由临时清理器在该GUI退出后收走；正式C++测试源码和原有日志未删除。

**实验室四桨 ROV 接入实艇的条件**

1. **反馈与时钟。** 用有效的融合位置、姿态、速度和采样时间替换 Gazebo 真值。融合尚未进入 READY，见 §13.18。当前 `NmpcNode` 要求仿真时间，实机入口需单独设计。
2. **动力学与分配。** 用本艇实测数据确定质量、惯量、浮力与重浮心，辨识附加质量和阻尼。核对每台推进器的安装位置、轴向和通道，标定正反向推力、死区与可用范围，再验证请求力到实际输出的映射。
3. **控制器整定与验证。** 用本艇模型重新整定代价权重、尺度、约束、控制周期与预测时域。在 lab 或 Pi 实测初始化、周期耗时与传输延迟，先验证同一目标下的跟踪、饱和与超时行为。仿真的 100 ms 和 1.5 s 只作试算起点。

八桨还要按其几何与可控方向重新确定控制量和分配关系，见[双平台设计](docs/PATH_TRACKING_DESIGN.md#two-auv-platforms)。第 10 轮的同任务 PD 比较与个人独立诊断仍待完成。

<a id="fixed-s-case"></a>

### 17.8 固定 S 弯与四桨 NMPC（2026-12-06）

**用途。** 在原 Jazzy/Hippo 入口发一次 home 水平目标，跟踪具有正、负曲率的定时参考。A 批用于量出四桨的弯道跟踪误差。缺省 `reference_mode:=line` 复现原直线。固定 S 弯不读地图。控制基线已推送至 `d0a397f`；以下为该提交之后的开发。代码、函数与 16 点数值例见[总体设计 §7.8](docs/PATH_TRACKING_DESIGN.md#ego-rov-design)。

**运行（Ubuntu 24.04 / ROS 2 Jazzy）。** 按 §17.7 的第一终端建立独立 `trial`、构建三个包并生成 `session.bash`，后续各终端先 source 同一个会话。要跑测试，构建时用 `-DBUILD_TESTING=ON`，然后执行 `ctest --test-dir "$trial/build/rov_control_core" --output-on-failure` 和 `ctest --test-dir "$trial/build/rov_control_ros" --output-on-failure`。控制终端执行：

```bash
ros2 launch rov_bringup hippo_nmpc.launch start_simulation:=false start_rviz:=true \
  reference_mode:=fixed_s shadow_mode:=false jit_functions:=true runtime_dir:="$ROV_NMPC_RUN/runtime"
```

等待控制器 JIT 初始化完成。复现 **−0.70 m 出生**的实验时，下一终端先打开世界；另一个终端从外部包的已安装启动文件派生本次专用的出生配置。该文件只改模拟初始 Z。实测的起点 XY 为 (1.3, 1.0) m，航向约 +90°。下列命令沿用默认艇名 `uuv00`；测量时使用独立仿真命名空间 `s_curve_a`。

```bash
# 世界终端
ros2 launch ustrov_sim start_gazebo.launch.py start_gui:=true

# 出生终端，已加载同一会话
spawn_src="$(ros2 pkg prefix --share ustrov_sim)/launch/spawn_vehicle.launch.py"
python3 - "$spawn_src" "$ROV_NMPC_RUN/spawn_vehicle_case.launch.py" <<'PY'
from pathlib import Path
import sys
text = Path(sys.argv[1]).read_text()
assert text.count("'-0.5'") == 1, "上游出生配置已变，请核对 --z"
Path(sys.argv[2]).write_text(text.replace("'-0.5'", "'-0.70'"))
PY
ros2 launch "$ROV_NMPC_RUN/spawn_vehicle_case.launch.py" vehicle_name:=uuv00 \
  use_sim_time:=true fake_state_estimation:=true fake_vision:=false
```

在操作终端确认诊断已 READY、反馈速度稳定在 0.03 m/s 内，立即沿初始艇首发一次目标。RViz 会显示计划、预测和实际艇迹。若仅使用 §17.7 的默认仿真，出生 Z 为 −0.50 m；本次该初态在两秒末端观察结束前触发了停试高度。水平控制没有独立垂向推力。

```bash
ros2 topic echo /uuv00/nmpc/diagnostics --once
ros2 topic echo /uuv00/odometry --once --field twist.twist.linear
ros2 topic pub --once /uuv00/goal geometry_msgs/msg/PointStamped \
  '{header: {frame_id: uuv00/home}, point: {x: 0.40, y: 0.0, z: 0.0}}'
ros2 topic echo /uuv00/nmpc/diagnostics --once
# 完成观察后停止，也可随时主动停止。之后关闭各 launch，按 §17.7 清理。
ros2 service call /uuv00/nmpc/stop std_srvs/srv/Trigger '{}'
```

**实测。** 前方 0.40 m、偏移比 0.14、节点间隔约 3.387 s、总时长 23.706539 s。规划曲线相对起终点连线的横向极值约 ±30.54 mm。ROS 记录取 Gazebo Odometry、reference_pose、planned_path、predicted_path、实际收到的 thruster_command 和诊断。按参考戳对相邻反馈位置线性插值、航向按最短角插值，再计算水平距离和航向误差。求解预测只用于检查窗口长度。第一次在生成艇后过早发目标，起速校验拒绝，执行步数 0；后两次等待实际速度稳定再发目标。

| 出生 Z | 完成情况 | 同刻水平误差 RMS / 最大值 | 最大航向误差 | 收到非零命令 / 峰值绝对油门 |
|---|---|---:|---:|---:|
| −0.50 m | 完成运动，到发目标后 25.14 s 上浮至 −0.14978 m，触发原 −0.15 m 高度门槛；终点两秒观察未完整 | 0.462 / 1.171 mm（244 点） | 0.0287° | 251 / 0.14016 |
| −0.70 m | 完成运动与预定终点观察，最后一帧 Z 为 −0.34179 m；诊断累计拒绝 0，主动停止服务成功并收到零命令 | 0.457 / 1.172 mm（250 点） | 0.0347° | 257 / 0.14015 |

深起始工况实际艇身中心横向达到 −30.37 / +30.60 mm。下图上栏将起终点连线转至横轴，中栏为按时间对齐的世界 XY 距离误差，下栏展示实际世界 Z 与停试高度。适用范围是本次低速空旷水平仿真。B 批需用单柱几何另测最近艇身净空。

![固定 S 弯的实际水平轨迹、同刻误差和两种初深的上浮过程](docs/fixed_s_gazebo.png)

**追一拍真实数据。** 深起始运行在仿真时间 13.184 s 发布的参考 XY 为 (1.318745, 1.234279) m。诊断所引用的 13.180 s 反馈 XY 约 (1.31770, 1.23451) m；下一候选的预计生效时刻为 13.260 s，该时刻预测初态 XY 约 (1.31902, 1.23719) m。这份候选请求前向力 0.177747 N 和偏航力矩 0.0038988 N·m，对应四桨分配力约 (0.03333, 0.06212, 0.05518, 0.02712) N。此条诊断中的上一笔已施加估计为前向 0.183813 N，候选要通过发布检查后才写入历史；四桨力取自分配模型。

**源码对照与测试。** 在 Jazzy 所在 Ubuntu 单独编译 EGO-Swarm 官方 ROS 2 提交 `23a8d5a` 中的 `UniformBspline`，以相同十个控制点覆盖 7 段、701 个时刻。相对上游 De Boor 及一、二阶导数样条，三项最大范数差约为 1.35×10⁻¹⁵ m、9.74×10⁻¹⁷ m/s、7.72×10⁻¹⁷ m/s²。数学库 64 个、ROS 层 47 个 GoogleTest 用例通过，共 12 个 CTest 入口。新增覆盖差分、符号翻转、终点保持、活动盒、起步拒绝、整窗进入工作线程和显示。已运行的上游对照限于样条数学文件；二维搜索及避障优化待 B 批。

实验结束后控制节点和 RViz 已退出。外部 Gazebo 进程在 SIGINT 超时后由 launch 发出 SIGTERM 并退出；停止服务和零命令已在关闭窗口前确认。本次专用约 94 MB 的构建、JIT 和运行目录及辅助夹具已清理，图和正式回归代码随工程保留。

<a id="auv2-offline"></a>

## 18. 八桨 AUV 的估计、分配、艇况与手柄开环（2026-12-24）

本节前半部分的离线程序可以从实包读 IMU、做静止对齐、用合成压力和对底速度校验 ESKF，也可以单独输入期望力和力矩，查看 T1–T8 的推力及饱和残差。两个程序各自独立。这两个程序都没有执行器输出。独立的开环软件见 [§18.6](#auv2-wired)。四桨的 USTROV、HippoFusion、HippoAllocator 和 NMPC 均沿用原入口。

**代号（2026-12-23）。** 本仓的八桨代号由 `auv8` 统一改为 `auv2`，指第二代 AUV。包名、目录、话题、配置、CMake 开关和文档锚点一起改。此前归档的源码包、录包和 Jetson 上的 `auv8_runs` 目录保留旧名。

**当前版本。** 已验证[艇端回显](#auv2-echo)和固定 101300 Pa 的外压换算，笔记本 URGC 和艇端的开发分工见[艇况、回显与执行链路](docs/PATH_TRACKING_DESIGN.md#auv2-urgc-plan)。后续由地面站显式发起[压力标定](docs/PATH_TRACKING_DESIGN.md#auv2-pressure-reference)。12 月 18 日归档的源码包仍采用当时的 20 帧临时零点，不包含以上变更。PID 留给首个自动闭环。

### 18.1 只跑数学库和分配算例

在 Ubuntu 的 `ROV_Control` 目录开始。需要 C++17、CMake、Eigen3、yaml-cpp 和 GoogleTest。构建文件放在新的临时目录。

```bash
src="$PWD"
out=$(mktemp -d -t auv2-check-XXXXXXXX)
cmake -S "$src/src/rov_auv2_estimation" -B "$out/filter" -DAUV2_WITH_AMENT=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build "$out/filter" --parallel 4
ctest --test-dir "$out/filter" --output-on-failure
cmake -S "$src/src/rov_control_core" -B "$out/core" -DROV_CORE_WITH_AMENT=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build "$out/core" --parallel 4
ctest --test-dir "$out/core" --output-on-failure
printf '0 0 -2 0 0 0\n0 0 6 0 0 0\n' | "$out/core/auv2_allocation_demo" "$src/src/rov_bringup/config/auv2_thrusters.yaml"
```

按机体前、右、下（FRD）输入三个力 Fx、Fy、Fz（N）和三个力矩 Mx、My、Mz（N·m）。力矩参考点暂取筒心 O。[几何文件](src/rov_bringup/config/auv2_thrusters.yaml)末两列的 **±1 N 是算例限制**。上浮 2 N 时，四个垂直桨各 +0.5 N。下潜 6 N 时，各桨最多 −1 N，合计只能下推 4 N，输出 `residual[2]=2`。每行输出一条 JSON，文件结束或 Ctrl+D 退出。未核定重心、桨向、推力曲线、中位死区、实装布线与断链保护。

### 18.2 选择一版 ROS 2 接口

使用干净 Bash 和 ROS 2 Jazzy。需要 ROSIDL、rclcpp、std_msgs、geometry_msgs、rosbag2_cpp 与 MCAP 存储插件。新旧版本分别构建，不能叠加 `px4_msgs`。本节用于隔离测试和回放旧包。艇上日常更新与启动见 [§18.4](#auv2-live)。

| 输入 | 接口 | `PX4_WS` |
|---|---|---|
| 6C 现用 PX4 `672f8660e0` | 状态 v5，七字段压力 | 艇上固定放在 `/home/nvidia/auv2_deps/px4_ws_672f8660e0` |
| 12 月 17 日录包，PX4 `935addf1d6` | 状态 v4，六字段压力 | 只在回放旧包时用 `px4_msgs` 提交 `df266a08` 另建 |

从 `ROV_Control` 目录运行，第一行填所选消息工作区的实际路径。换版本时另开终端。新目录隔离生成的消息、构建缓存和日志。

```bash
PX4_WS=/home/nvidia/auv2_deps/px4_ws_672f8660e0
source /opt/ros/jazzy/setup.bash
source "$PX4_WS/install/local_setup.bash"
ros2 pkg prefix px4_msgs
src="$PWD"
out=$(mktemp -d -t auv2-ros-XXXXXXXX)
cd "$out"
export CMAKE_BUILD_PARALLEL_LEVEL=4 MAKEFLAGS=-j4
packages=("$src/src/rov_auv2_estimation" "$src/src/rov_control_core" "$src/src/rov_bringup")
colcon build --base-paths "${packages[@]}" --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/local_setup.bash
test -x install/rov_auv2_estimation/lib/rov_auv2_estimation/auv2_replay
colcon test --base-paths "${packages[@]}" --packages-select rov_auv2_estimation rov_control_core --return-code-on-test-failure
colcon test-result --verbose
ros2 launch rov_bringup auv2_estimate.launch --show-args
```

若工作区只有旧四桨接口或缺少 `px4_msgs`，默认只编译数学部分，避免影响原四桨工作区。需要明确拒绝这类环境时，对估计包配置 `-DAUV2_WITH_PX4=ON`。仅凭话题名称不能验证七字段压力消息，实际运行固件提交还需现场核实。

### 18.3 回放和核对输出

先按 §18.2 用 v4 消息构建，保持该终端。下面是 MEE 完整工作区中的 12 月 17 日静止包。它没有水压话题，默认配置会以“缺少压力实例或气压选源”拒绝，所以先生成一份 `water_id: 0` 的配置。也可把已有的单个 MCAP 文件路径直接传给 `auv2_replay`。文件 SHA-256 为 `25d3369462c48b1416c4069d299a9b0cda3277d701b57fa5380b7e6db6cb7437`。

```bash
archive="$src/../../outputs/Jetson_J1a_20261217/J1a_TELEM2_px4_static_20261217.zip"
unzip -p "$archive" J1a_TELEM2_20261217/px4_static/px4_static_0.mcap > "$out/static.mcap"
sha256sum "$out/static.mcap"
sed 's/^  water_id: .*/  water_id: 0/' "$src/src/rov_bringup/config/auv2_estimation.yaml" > "$out/static.yaml"
ros2 run rov_auv2_estimation auv2_replay "$out/static.yaml" "$out/static.mcap"
```

[回放入口](src/rov_auv2_estimation/src/recording.cpp)按录包接收时刻驱动会话，在各自源采样时刻做计算，不创建 ROS 节点。先核对状态版本、数据类型、CDR 和 RIHS 类型摘要。返回码 1 表示输入或配置错误。返回码 2 表示录包有非上锁报告、末帧上锁或所需估计无效，或对齐后的连续性检查失败。`water_id: 0` 时不要求深度，启用 DVL 时还要求对底速度。

回放逐条检查。首次对齐后若有重置，或任一必需分量从有效变成无效，`continuity_lost` 就保持为真，末帧恢复后也会返回 2。深度和对底速度分别从首次有效开始检查。返回 0 和 `passed: true` 仅说明这份输入记录通过了软件检查，还需按 [§18.4](#auv2-live) 对照原始缺口、实机输出和停机结果。回放不创建实时发布者，无法替代发布者冲突检查。

| 证据 | 离线结果及适用范围 |
|---|---|
| 12 月 17 日真实静止包 | 读到 16,755 条，含 119 帧上锁状态和 10,574 帧 IMU。18 帧早于首次上锁报告，末尾 1 帧等不到加计右端点。10,555 个对齐样本交给估计器，其中含初始化样本。未用飞控姿态或位置作反馈。v5 程序在解码前拒绝 v4 录包。 |
| 静止倾角 | 最初 300 帧等权方案的末帧俯仰为 6.75°。改为至少 5 s 且不少于 300 帧，按积分时长加权后，末帧横滚 4.24°、俯仰 7.79°。同段比力反算约 4.21°、7.74°。只检查内部一致性，没有独立姿态真值、有效 XY、绝对航向、水深或 DVL。 |
| [合成 MCAP](src/rov_auv2_estimation/test/test_recording.cpp) | 两种消息环境均写入、读回压力双实例、空气选源、IMU、上锁状态和对底速度。合成下移 0.10 m，末值满足 0.002 m 测试容差。覆盖错误摘要、失锁、选源切换和非上锁报告。实物探头、A50 和现场精度仍待验证。 |
| 12 月 18 日历史验证 | MEE 的 Jazzy 使用从 Jetson 核过原文的消息子集分别构建。v4、v5 各 85 个 GoogleTest 用例通过，含八桨 35 个。另有 8 个 CTest 入口。隔离的本机 ROS 图验证过 v5 节点、显式水面确认、断流和重复发布者。一次复测观察到系统时钟前跳约 578 ms，过期输入被拒绝。稳定后复跑通过，并增加一次中断连续拒绝 75 帧的回归用例。 |
| 12 月 22 日固定参考气压 | MEE 的 Jazzy 对照 v4 与 v5 各四份 PX4 消息，按字段顺序核对摘要后独立编译，两套环境各通过采样及会话 16 项、ESKF 8 项、MCAP 4 项。12 月 17 日实包 v4 读到 16,755 条、IMU 步数 10,555、外压帧 0，`surface_pa=101300`、`depth_valid=false`、`depth_m=null`。v5 按预期拒绝 v4 状态。5 m 合成测试仅验证感压面换算。 |
| 12 月 22 日 Jetson 原生测试 | ARM64 上独立构建 v4 和 v5，估计器各通过 28 项。v4 读完旧包，末帧横滚 4.24°、俯仰 7.79°，水压帧 0。v5 在反序列化前拒绝旧包。第一次测试找不到合成消息 `BottomTrack` 的定义，把本版安装目录加入测试进程的 `AMENT_PREFIX_PATH` 后复测无该警告。分配器另通过 8 项，Eigen 编译时出现一条 `-Wmaybe-uninitialized` 警告。每桨限 ±1 N 时，输入 `Fz=6 N`，实际算出 4 N，残差 2 N。数值限额仅用于离线测试。 |
| [八桨分配](src/rov_control_core/src/tracking/auv2_allocator.cpp) | 48 个系数与图纸换算 CSV 相差最多 4.51×10⁻¹⁰。健康、8 种单桨、28 种双桨失效各 80 组，与 SciPy 有界最小二乘比较，加权残差平方和至多高出参考值 4.27×10⁻¹⁴。两根同组失效时秩降至 5。比较可实现的合力、力矩与最优性，逐桨解可以不唯一。 |

<a id="auv2-live"></a>

### 18.4 上艇运行：一条命令的只读估计

[auv2_estimate.launch](src/rov_bringup/launch/auv2_estimate.launch) 同时启动串口程序 MicroXRCEAgent 和估计器，只读飞控数据。它不解锁、不发执行器指令，也不启动混控或控制器。初次对齐或重置后重对齐要求新鲜上锁状态。通过对齐后，解锁或暂时收不到飞控状态时仍传播估计。与笔记本联调见 [§18.6](#auv2-wired)。

```text
Pixhawk 上电 → 自动启动 ms5837 和 uxrce_dds_client → TELEM2 → Jetson /dev/ttyTHS1
→ MicroXRCEAgent → 估计器 → /auv2/state/eskf/estimate（50 Hz）
```

<a id="auv2-board-replacement"></a>

**更换 Pixhawk 后先核对板号。** Jetson 上简表在 `/home/nvidia/Desktop/AUV2_Pixhawk6C_20261223/换板速查.txt`，与 `px4_fmu-v6c_default.px4` 同目录。同一份 `.px4` 只提供同一构建，原板参数和 [SD 卡启动文件](https://docs.px4.io/main/en/concept/system_startup#starting-additional-applications-extras-txt)要分别查。串口启动配置默认[禁用](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/Tools/serial/generate_config.py#L281-L296)，[DDS 模块](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/uxrce_dds_client/module.yaml#L1-L13)没有指定默认端口。

先在 QGC 的 MAVLink Console 逐条读 `ver all`、`uxrce_dds_client status`、`param show UXRCE_DDS_CFG`、`param show -q SER_TEL2_BAUD`。查新板 TELEM2 是否已分给其他服务。未运行时先查[串口启动配置](https://docs.px4.io/main/en/middleware/uxrce_dds)和启动日志。已经运行但未连接时再查线束、波特率和 Jetson 串口占用。用 `fuser /dev/ttyTHS1` 核对实际持有者。不要整表导入其他板的校准。物理隔离推进器后按新板分别核对水压设备号、空气选源、[上锁输出和失联设置](#auv2-bench-settings)。

**12 月 25 日下午换板实测。** 替换板回传固件提交 `672f8660e0`，`UXRCE_DDS_CFG=0`。QGC 报告飞控端 DDS 未运行，15:19 和 15:24 启动的两套 Agent 均打开了串口。保留一套后，只改 `UXRCE_DDS_CFG` 为 102 并回读保存，本次按授权单独启动一次飞控端 DDS。原进程约 6 秒收到 1,339 帧 IMU、12 帧状态，300 帧姿态全部有效，`ms5837 status` 显示未运行，深度均无效。未做替换板冷启动验收。

**原板的上电验证。** 2026 年 12 月 23 日在原 6C 上写入前两项并回读。Jetson 和接收端保持运行，飞控单独断电三次。三次上电都恢复了机内实例 0、外置实例 1，两个采样时刻均递增，空气源保持机内，DDS 重新连接。Jetson 上的估计程序仍由人启动。下表仅为原板记录。依据见[上电自启动](docs/PATH_TRACKING_DESIGN.md#auv2-autostart)。

| 位置 | 值 | 作用 |
|---|---|---|
| SD 卡 `/fs/microsd/etc/extras.txt` | `ms5837 -X -b 2 start` | 每次上电启动一次外置水压计 |
| `UXRCE_DDS_CFG` | `102`，即 TELEM2 | 上电启动串口转发 |
| `SER_TEL2_BAUD` | `921600` | 与 Agent 一致，12 月 23 日实读已是此值 |
| `CAL_BARO1_PRIO` | `0` | 外置探头不参与空气气压选源，12 月 23 日已保存 |

**Jetson 同步。** 先停止旧估计进程，检查源码和安装目录的配置。临时改过安装目录的 YAML 先另存。只在主仓工作树干净、无本地独有提交时快进更新，出现分歧保留原状。使用本艇的 v5 环境，无需刷飞控或重新设置自启动。以下命令在 Jetson 的 Bash 执行，先逐项核对 Git 状态。

```bash
cd /home/nvidia/Desktop/main/Control_Sys_AUV
git status --short --branch
git fetch origin main
git switch main
git log --oneline origin/main..HEAD
# 上一条没有本地独有提交，再继续
git merge --ff-only origin/main
git rev-parse --short HEAD
cd ROV_Control
```

**首次部署或更新代码。** 以下命令适用于待测版本已经同步到 Jetson 的情况。更新前先核对板端的 Git 改动、安装目录里临时调整的参数和启动时指定的配置。新版本改变了 [AuvEstimate.msg](src/rov_auv2_estimation/msg/AuvEstimate.msg)，发布者和读取这条消息的程序都要按同一版重编译。PX4 消息未改。在 Jetson 的 `/home/nvidia/Desktop/main/Control_Sys_AUV/ROV_Control` 执行。`--base-paths` 让 colcon 只看这两个包，避免引入四桨依赖。

```bash
source /opt/ros/jazzy/setup.bash
source /home/nvidia/auv2_deps/px4_ws_672f8660e0/install/local_setup.bash
colcon build --base-paths src/rov_auv2_estimation src/rov_bringup --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DAUV2_WITH_PX4=ON
source install/local_setup.bash
colcon test --base-paths src/rov_auv2_estimation --return-code-on-test-failure
colcon test-result --all
ros2 interface show rov_auv2_estimation/msg/AuvEstimate | grep -E 'imu_short_gaps|depth_reset_count|tilt_accepted'
```

`~/.bashrc` 末尾放下面两行，新开的终端就能直接使用。第二行让终端和 launch 一样只走本机共享内存，缺了它看不到这些话题。首次加入后执行一次 `ros2 daemon stop`，清掉按旧设置启动的后台进程。

```bash
source /home/nvidia/Desktop/main/Control_Sys_AUV/ROV_Control/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=SHM
```

**每次使用。** 推进器动力和信号断开，飞控保持上锁。先把艇放稳，启动后预留约 20 s，再看下表的有效位。最短 5 s 静止对齐从收到新鲜上锁状态和合格 IMU 样本后开始。单独测转动时，建议姿态和深度都有效后再放稳至少 10 s，再缓慢手动转动艇体。这是试验建议，软件没有额外倒计时。超过近静止门限只暂停重力校正，IMU 继续传播。解锁或上锁状态超时会禁止弱纠偏。迟到的解锁报告若推翻对齐期间的上锁条件，须重新对齐。Ctrl+C 同时停止两个程序。同一串口只能有一个 Agent，已有 Agent 在运行时加 `start_agent:=false`。

```bash
ros2 launch rov_bringup auv2_estimate.launch
# 另开终端
ros2 topic echo /auv2/state/eskf/estimate
```

| 字段 | 正常值 | 含义 |
|---|---|---|
| `status_fresh`、`disarmed_fresh`、`sources_consistent` | `true` | 台架要求上锁。`status_fresh=false` 时锁态未知，`report_us` 是估计报告时刻 |
| `attitude_valid`、`depth_valid` | `true` | 静止对齐完成，外压通过检查 |
| `air_device_id`、`water_device_id` | `4028193`、`5142033` | 空气气压来自机内，水压来自外置探头 |
| `imu_interruptions` | 按启动和运行分开看 | 本进程累计 IMU 中断次数。原因和接收时刻见 `last_imu_fault`、`last_imu_fault_us` |
| `imu_interruptions_after_alignment` | `0` | 首次对齐后累计的 IMU 中断次数。重新对齐也不清零 |
| `reset_count` | 首次对齐后不增加 | 核查时钟、发布者、对齐条件和 IMU 的实际重置原因 |
| `tilt_motion_skips`、`tilt_degraded`、`tilt_weak_updates` | 静置后无持续冲突 | 依次记录运动跳过次数、持续方向冲突和上锁稳定后弱校正次数 |
| `imu_short_gaps` | 与原始数据逐次核对 | 本进程获准的单帧近似次数，单独统计 |
| `last_gap_missing_us`、`last_short_gap_us` | 无近似时均为 `0` | 最近一次近似的陀螺覆盖差，以及缺口后第一帧的源时刻，单位均为 μs |
| `imu_degraded` | 正常为 `false` | 近似后 2 s 内为 `true`，仍要分别检查姿态和深度是否有效 |
| `q_local_frd` 的 `x`、`y` | 各乘 114.6 | 倾角不大且相对航向接近 0 时，约等于横滚、俯仰的度数 |
| `depth_m` | 看入水前后的差 | 按固定 101300 Pa 换算，空气中通常不为 0 |
| `depth_reset_count` | 常规静置时不增加 | 本段内垂向恢复次数。恢复帧仍无效，下一合格压力正常融合后才重新有效 |
| `tilt_accepted`、`tilt_rejected` | 静稳时观察接受次数增长 | 本段内重力校正接受、拒收次数。运动门限未通过时不尝试校正，两项都不增加 |

**第 4 步验收（2026-12-24 更新）。** 先确认启动日志中的 IMU 覆盖容差、参考周期和恢复期依次为 500、4500 和 2000000 μs。默认值来自[八桨配置](src/rov_bringup/config/auv2_estimation.yaml)的 `timing` 部分。只编辑安装目录的副本会在重新安装时被覆盖。旧 YAML 缺少 `imu_short_gap_period_us` 时关闭近似，和显式设为 0 一样。启动日志还应显示深度恢复 1000000 μs、倾角校正开、静止 200000 μs、间隔 50000 μs。核对安装的八桨 YAML 中 `pressure.recovery_margin_m` 为 0.15、`recovery_speed_m_s` 为 3.0。不要再加载旧测试用的 `offline_gyro_500.yaml`。两个新开关、失效边界与重放规则见[上锁对齐和运动中的估计](docs/PATH_TRACKING_DESIGN.md#auv2-depth-tilt)。

1. **启动段单列。** 录下完整启动过程、原始 IMU、飞控状态、两路压力、空气选源和估计输出。记录数据到齐、首次姿态有效、首次深度有效的时间和启动中断数。等不到有效状态不能通过。启动中断数为总次数减去首次对齐后的次数。
2. **运行段检查连续性。** 从首次姿态有效开始，要求上锁新鲜、来源一致、空气源保持机内、姿态不中断、无新增重置。深度从第一次有效起持续有效。建议两项都有效后再静置记录至少 60 s。用整段数据核对，不能用一张末帧截图验收。
3. **核对每次近似。** 检查 `imu_short_gaps` 每次增加时对应的原始时间戳和两种积分时长，以及随后恢复期的标志。报告近似和中断次数、观测时长与最短缺口间隔。2 s 是恢复期，目前没有设每分钟次数上限。持续高频近似即使姿态连续，也要单列排查链路质量。两秒内再次缺帧、连续缺多帧或断流超时应失效，故障注入测试另算。具体判据见[单帧近似](docs/PATH_TRACKING_DESIGN.md#auv2-imu-gaps)。
4. **停止。** Ctrl+C 后核对本次启动的节点与 Agent 均已退出、串口已释放。手动复用的外部 Agent 由其启动者管理。

**Jetson 旧版实测（2026-12-23，`36e293e`，上锁、静置、探头在空气中）。** 首次 10 s 测试未完成对齐。随后两轮从六路数据到齐起各采集约 60 s。下表的两列回放使用同一行的原始数据，只改变陀螺覆盖容差。

| 采集时间 | 实时配置 | 回放 150 μs 中断次数 | 回放 500 μs 中断次数 | 500 μs 回放末态 |
|---|---|---:|---:|---|
| 17:45 | 150 μs | 14 | 4 | 姿态和深度无效 |
| 18:05 | 500 μs 临时副本 | 17 | 5 | 姿态和深度有效 |

18:05 这一轮，启动后 7.97 s 数据到齐，14.97 s 姿态有效，15.05 s 深度有效。实机共中断 5 次，前三次发生在首次对齐前。其余两次扣除对时影响后仍缺约 4.55 和 4.50 ms 的 IMU 积分，姿态分别失效 5.02 和 8.06 s。60.20 s 中姿态累计有效 40.12 s，深度累计有效 39.92 s。外压 1,206 帧，两路压力错误计数均为 0，303 帧空气选源都指向机内。按当时全程零中断的要求，第 4 步未通过。记录结束后程序退出，串口已释放。尚未用已知浸深验证深度。

**MEE 回放对照（2026-12-24，v4，未连接 Jetson）。** 使用 [§18.3](#auv2-offline) 中 12 月 17 日的静止包，`water_id: 0`。原包内 2,706 个超过 8 ms 的间隔都有实际积分覆盖，陀螺时长与源间隔最多相差 17 μs，近似和中断均为 0。对照副本只保留 IMU 与上锁报告。按接收顺序从 0 编号，保留各帧时间。两种模式都用 500 μs，对照组只把 `timing.imu_short_gap_period_us` 改成 0。

| 人为移除的 IMU 序号 | 关闭近似时，对齐后重置 | 启用近似时，近似 / 对齐后重置 | 启用近似后的判定 |
|---|---:|---:|---|
| 216，尚未对齐 | 0 | 0 / 0 | 启动时重置一次，随后正常对齐 |
| 4792 和 6028，相隔约 7.05 s | 2 | 2 / 0 | 姿态连续，两次缺口分别为 4455、4501 μs |
| 10154，末段单帧 | 1 | 1 / 0 | 姿态连续，结束前退出降级 |
| 10399，接近录包末尾 | 1 | 1 / 0 | 姿态连续，结束时仍在降级期 |
| 4792、4793，连续两帧 | 1 | 0 / 1 | 重新对齐，回放返回 2 |
| 4792 和 4820，两次相隔约 158 ms | 2 | 1 / 1 | 第二次触发重置，回放返回 2 |
| 4792 至 4831，连续 40 帧 | 1 | 0 / 1 | IMU 超时，回放返回 2 |

三种故障注入在结束前都恢复了姿态，整段仍未通过。额外删除两个新增配置字段的旧格式副本与关闭近似组判定一致。以上只检查静止包的连续性，未包含真实水压。12 月 23 日实测的两个陀螺间隔在[适配器测试](src/rov_auv2_estimation/test/test_sample_adapter.cpp)里搭配了合成加计窗口，能否接受当时的完整样本仍需用 Jetson 的原包核实。

**单帧判据的范围。** 用同一旧包逐个移除中间一帧，仅检查相邻两帧的时间窗口。10,572 个位置中有 2,626 个符合单帧候选条件。其余缺口本身或相邻积分时长超出短周期范围。逐个移除连续两帧的 10,571 个位置均被拒绝。这是旧包采样时序上的分类检查，不能用这个比例推算现有固件的恢复率。

**MEE 本机测试（单帧策略单独验证，尚未启用两项校正）。** v4、v5 两套消息分别通过 39 个 GoogleTest 用例，另有 3 个 CTest 入口。独立构建的 33 个纯 C++ 用例通过 AddressSanitizer 和 UndefinedBehaviorSanitizer 检查。v5 节点使用 `start_agent:=false` 和合成的上锁、IMU、空气源及两路压力消息。单帧近似后姿态和深度保持有效，恢复期内再次缺帧、长时间断流分别重置一次，重新对齐后恢复。另验了源时刻领先 300 和 2000 μs 时姿态不误失效，超至 2001 μs 时拒绝。未做 Jetson 新版第 4 步实测。

**装艇复核。** 先确认飞控报告的前、右、下与艇体方向一致。静止对齐后依次缓慢抬艏、右舷下倾、回到原位，分别看俯仰、横滚的符号和回位偏差。量取感压面相对估计原点的前、右、下偏移（m），配置 `pressure.arm_frd_m` 默认三项为 0。探头在原点前方 0.30 m 时，单纯抬艏 20° 就能让感压面上升约 0.10 m。先在固定姿态下验证外压差，再检查倾斜时的深度补偿。

**早期演练，深度恢复和运行中倾角校正均关闭（2026-12-23，MEE 的 WSL，非实机）。** 替身 Agent 回放 12 月 17 日真实静止 IMU，水压为合成数据，20 Hz，噪声标准差 62 Pa，取自 12 月 23 日空气录包。每次约 60 s。

| 情形 | 结果 |
|---|---|
| 启动与停止 | 约 5 s 后姿态、深度有效，一次 Ctrl+C 两个程序都退出 |
| 全静止，无水压 | 倾角最多变化 0.17° |
| 全静止，有水压 | 六组噪声下倾角最多偏 1.7°–2.4°，噪声设为零仍偏 1.4° |
| 10 s 慢降 10 cm | 深度增加 0.101 m，倾角最多偏 2.2° |
| 2 s 快降 10 cm | 倾角最多偏 8.3° |
| 瞬间改变 20 cm | 45 帧被拒，深度无效约 2 s 后恢复 |
| 丢 1 帧 IMU | 姿态和深度无效约 8 s，静止重对齐后恢复 |

**旧版 `f4fa484` 的 MEE 复测（2026-12-24，启用深度恢复与倾角校正）。** 下表使用同一段 12 月 17 日实录静止 IMU（10,574 帧）。单独回放原包时指定 `water_id: 0`，倾角接受 985 次、拒收 0 次，未近似或中断。该包没有外压。其他行只取真实 IMU 样本和源时刻，给 [EstimationSession](src/rov_auv2_estimation/src/session.cpp) 合成上锁、机内选源和 20 Hz 外压。IMU 接收时刻设为源时间加 10 ms，外压采样比发布时间早 8860 µs，30 s 后改变压力，参考气压 101300 Pa。只模拟探头移动，飞控没有相应运动。

每条带噪工况各用 6 组标准差 62 Pa 的独立高斯噪声，同一种子分别关闭两项、只开倾角、只开恢复、两项都开。表内角度是每次运行中重力方向相对首次对齐的最大变化，区间为 6 次的最小值到最大值。它反映姿态受压力牵动的程度，不给出绝对角度精度。

| 合成外压工况 | 两项关闭 | 两项开启 | 两项开启后的深度 |
|---|---:|---:|---|
| 保持水面压力并叠加噪声 | 1.31°–1.94° | 约 0.13° | 末 5 s 均值在零附近，偏差小于 2 mm |
| 10 s 内线性增加 10 cm | 2.01°–3.60° | 约 0.13° | 末 5 s 均值 9.88–9.99 cm |
| 2 s 内线性增加 10 cm | 5.90°–11.77° | 约 0.13° | 末 5 s 均值 9.88–9.99 cm |
| 瞬间增加 20 cm | 13.02°–29.67° | 约 0.13° | 每次拒收 21 帧，垂向恢复 1 次，无效约 0.87 s |

单独开倾角校正时，20 cm 阶跃的深度无效 2.57–2.96 s。只开深度恢复时，无效约 0.87 s，倾角最多变化 1.82°–2.70°。拒收满 1 s 才恢复，而深度无效期从上次合格样本超过 250 ms 才算起。四种组合均保留相同的 IMU 覆盖判据。上述复测与前一天的输入生成方式不同，只在本表内做对照。

**运动与失效检查。** 在 v5 本机 ROS 2 环境以 `start_agent:=false` 运行 12 s 合成试验，注入一帧缺失、相当于 4 m 的外压阶跃和约 5.73° 的抬艏回正。近似 1 次，降级约 2 s，整机未重置。深度恢复 1 次，恢复后读到 4.00 m。抬艏期间姿态保持有效，观测到峰值约 5.6°，倾角校正暂停。本机 ROS 图中未发现 `/fmu/in` 话题。

**水平加速的反例。** 用理想水平 IMU、恒定外压和零角速率，真实俯仰始终为零。从启动算静置 30 s，再施加 5 s 的前向 1 m/s² 加速度，启用倾角校正时估计偏至 1.29°，关闭时为 0°。另做先加速再减速的模拟。以姿态、深度首次都有效为起点，分别等 0.25 s、10 s 和 30 s，再依次施加 1 m/s² 和 −1 m/s² 各 1 s。三次俯仰误差峰值分别为 5.26°、1.96° 和 0.85°。第一组停止 60 s 后仍偏约 0.68°。静置有助于减少初期误差，不能靠有效位判断运动中的精度。

**深度恢复的反例。** 复用静止实测 IMU，从约第 25 秒起注入 20 Hz 合成水压，每组 6 个噪声种子。外压在 4 m 和 6 m 交替时，旧计时每组误重置 1 次，在 1–6 m 随机跳动时误重置 9–12 次。加入相邻读数检查后，两种输入均未触发重置。持续变到 4 m 仍正常触发一次恢复，约 1.10 s 后深度重新有效。原来 128 组对照结果不变。单探头仍有局限，持续错误的稳定读数可能触发恢复。随机跳动约 13–16 s 后，正常融合也可能接受错误读数，这与关闭恢复时一致。以上均为 MEE 本机试验。

**构建核对。** MEE 用 v4 和 v5 两套消息各通过 48 个 GoogleTest 用例（适配与会话 26、估计 15、录包 7）。colcon 另统计 3 个 CTest 入口。41 个非 ROS 用例通过 AddressSanitizer 和 UndefinedBehaviorSanitizer。Jetson 须先用实机 v5 原包回放，再按本节重做第 4 步。

**12 月 24 日追加的运动对照。** 上面 48 项构建和运动反例保留为 `f4fa484` 的结果。当前工作区调整了[会话](src/rov_auv2_estimation/src/session.cpp)、[倾角和深度融合](src/rov_auv2_estimation/src/auv_eskf.cpp)以及本包内数学核心。飞控状态只约束初次对齐、重对齐和弱纠偏。解锁或状态过期不清空已对齐的估计。重大的 IMU 缺口、时钟回退等仍会使估计失效。录包工具对台架运行仍要求全程上锁，`lock_lost` 单独报告。

- [水平加减速对照](src/rov_auv2_estimation/test/test_motion.cpp)的 40 组理想合成输入覆盖不同等待时间、加速度、是否反向减速及倾角开关。每组俯仰误差峰值小于 0.30°。冲突连续 3 s 标为降级。模拟约 2° 初始误差时，上锁稳定后弱纠偏，10 s 时余约 0.062°。解锁、上锁状态不明和较大冲突不放宽。仅靠加计无法区分缓慢持续加速和真实倾斜。
- 无有效 DVL 对底速度时，深度只直接更新垂向位置、速度及相应协方差。相同转向输入下，单独增加 10 cm 等效压力，停车 60 s 后俯仰误差由 −0.714° 降至约零。真实升沉的合成对照中，最大深度误差约 0.081 mm。20 cm 等效压力突变时深度暂失效 155 ms，最后仍会跟到错误的 20 cm。该修改隔离压力对倾角的影响，无法判别持续的水压偏差。
- 12 月 17 日 v4 静止原包重新回放，119 帧上锁、10,574 帧 IMU，倾角接受 984 次，运动筛选跳过 14 次，IMU 中断和重置均为零。原包没有水压。v5 真机联合复测见下文。

<a id="auv2-estimate-25"></a>

**12 月 25 日清零偏角后的只读静置（Jetson 检出 `8ee4872`，v5，UTC+8）。** 原观察端未匹配的记录见[节点发现](#auv2-shm-network)。确认旧服务退出、串口空闲，网线已接通。上锁，推进器动力和信号断开。先开本机观察端，13:11:44.894 临时启动 `auv2_estimate.launch`。运行参数为 500 µs 陀螺容差、4,500 µs 短周期、2 s 恢复、1 s 深度恢复、倾角校正开启、DVL 关闭。启动后 1.407 s 有估计输出，8.149 s 传感器和状态到齐，8.166 s 看到新鲜上锁，15.186 s 姿态首次有效，15.287 s 两项首次同时有效。

**第 4 步未通过。** 从首次两项有效起观察 60.002 s，包含此后所有无效帧。下表仅指这次现场复测，未启用 URGC。

| 项目 | 13:12:00.181 至 13:13:00.182 |
|---|---|
| 估计输出 | 3,001 帧。姿态有效 298 帧（9.93%），深度有效 293 帧（9.76%），上锁状态新鲜 1,780 帧。来源一致 3,001 帧。119 条原始状态均上锁。 |
| IMU | 原始 13,338 帧。启动期间中断 4 次，首次对齐后中断 554 次。估计重置计数 4 → 559，拒收计数 4 → 3,556。单帧近似、深度恢复和接收时钟回退计数均为 0。 |
| 压力 | 机内和外置各 1,201 帧，采样时刻均逐帧递增。外压 `5142033` 中位数 101,760 Pa，错误计数 17 → 17。301 帧原始空气选源均为机内 `4028193`。有效深度中位数 0.046 m，使用固定 101,300 Pa，未做浸深校验。 |
| 姿态 | ESKF 有效帧的横滚、俯仰中位数 +0.639°、+0.034°。QGC 整窗 6,007 帧为 +0.279°、−0.115°。两组统计样本不等，未逐帧配对。 |

启动至停止共 3,695 帧估计，其中 917 帧 `imu_check=stale_or_clock`。这个值是诊断帧数，不能按它累计中断。60 s 窗内观察端只见 49 对陀螺时刻差与积分长度的残差绝对值超过 500 µs。优先检查[时间新鲜度](src/rov_auv2_estimation/src/px4_sample_adapter.cpp)和[上锁状态](src/rov_auv2_estimation/src/session.cpp)，分别统计源时刻超前 2 ms、落后 150 ms 和相邻积分覆盖异常。首轮只有汇总，无法从中确定时差方向。13:13:00 对本轮 launch 发送 Ctrl+C，Agent 收到 SIGINT，启动程序返回 0，确认进程退出、串口释放。板端资料在[本次备份目录](#auv2-bench-settings)的 `static_Uo5M4N/summary.json` 与 `launch.log`。

**旧包回放与现场对时对照。** 同一安装版离线回放 12 月 23 日 18:05 的 v5 原包（19,637 条）通过。13,374 帧 IMU 的源时刻减录包接收时刻范围 −37.020 至 −0.339 ms，中位数 −2.847 ms。加计相对时差为 0，时效拒收 0 次。对齐前中断 3 次，对齐后 0 次，单帧近似 2 次。62 帧 DDS 对时估计偏移首末变化 −3.193 ms，最大单次变化 0.432 ms。另取 25 日 13:11:44 起的 7,625 帧 QGC 姿态，用日志接收时刻减去同帧 `time_boot_ms`（飞控开机至采样的毫秒数）。按 1 s 窗统计的时差中位数先增约 12 ms，再逐渐下降，最后 5 s 较最初 5 s 低 57 ms。两端时间均未回退。此处是 USB 链路观察，不能直接换算成 DDS 的误差。

<a id="auv2-clock-check"></a>

**时效和积分覆盖分开查。** [适配器](src/rov_auv2_estimation/src/px4_sample_adapter.cpp)先检查本帧的陀螺时刻和加计时刻。后者等于陀螺时间戳加 `accelerometer_timestamp_relative`。任一时刻比节点收到消息的时间早超过 150 ms，或晚超过 2 ms，都可触发时效拒收。源时间大幅回退也会返回同一诊断。通过后才比较相邻的积分覆盖。只调 500 µs 不会放宽前面的检查。`onStatus()` 对飞控状态使用 1.5 s 和相同的 2 ms 上限。原始上锁与收到新鲜上锁要分别统计。[估计输出](src/rov_auv2_estimation/src/auv_eskf.cpp)在姿态无效时提前返回，即使外压持续更新，也没有有效的融合深度。

本机固件在[时间同步回调](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/uxrce_dds_client/uxrce_dds_client.cpp#L75-L83)中使用估计偏移的相反数，在[运行循环](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/uxrce_dds_client/uxrce_dds_client.cpp#L786-L804)约每秒尝试更新。额外保留 `/fmu/out/timesync_status` 的协议、观测偏移、估计偏移和往返时间。[偏移计算与发布](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/lib/timesync/Timesync.cpp#L45-L108)区分观测和估计。先按原始时间回放，再核对偏移变化与相邻帧积分覆盖差的符号和发生时刻。录包接收时间和估计器回调时间不完全相同，QGC 的 USB 接收时间也不能代替两者。

<a id="auv2-clock-raw"></a>

**12 月 25 日七路复测，13:23:58.785 至 13:25:06.667。** 仍用 `8ee4872` 和同一组参数。先启用记录器，再启动只读估计和串口。上锁，推进器动力与信号均断开。以 13:24:06.667 数据到齐作为本次 60 s 起点，包含尚未完成对齐的时间。全程共 19,550 条，含 13,314 帧 IMU、两路压力各 1,202 帧、302 帧空气选源、120 帧状态、62 帧 DDS 对时和 3,348 帧估计。结束后本轮程序全部退出，启动程序返回 0，串口释放。

| 核验项 | 现场估计器输出 | 同次录包用 `auv2_replay` 离线重算 |
|---|---|---|
| 启动期 IMU 中断 | 2 | 3 |
| 首次对齐后的 IMU 中断 | 0 | 2 |
| 单帧近似 | 1 | 2 |
| IMU 时效拒收 | 0 | 0 |
| 末态 | 姿态与深度均有效 | 两项有效，但中间失效，退出码 2 |

- **现场。** 数据到齐后的 3,000 帧都报告上锁新鲜、来源一致。第 7.003 s 姿态首次有效，第 7.083 s 深度首次有效，分别连续 2,650 和 2,646 帧。两项共同有效约 52.90 s。13:25:03.851 第 12,706 帧的陀螺源间隔 9,047 µs，实测积分 4,546 µs，覆盖差 4,501 µs，加计覆盖差 4,054 µs。记录端在这里没有跳号。估计器只做一次近似，从 13:25:03.869 至 13:25:05.869 有 100 帧报告降级，随后恢复。机内和外置分别为 `4028193` 和 `5142033`，原始空气源始终为机内。外压中位数 101,730 Pa，错误计数 17 未增加。有效深度中位数 0.0439 m。
- **同窗姿态。** 13:24:13.749–13:25:06.649 内，ESKF 按四元数转 ZYX 欧拉角，2,646 帧横滚、俯仰中位数 +0.645°、+0.028°。QGC 同期 5,289 帧为 +0.272°、−0.116°，53 条心跳全部上锁。两端均接近水平，仍须用独立的艇体水平基准确认实际偏差。
- **时间。** 全程 IMU 源时刻减记录端回调时刻为 −35.503 至 −0.330 ms，中位数 −3.156 ms。陀螺、加计和状态均无超前或过期越限。DDS 估计偏移累计变动 −7.853 ms，最大单次变化 0.346 ms。本轮 USB 接收与飞控时间差的首末 5 s 中位数变化为 +8 ms。首轮的连续拒收这次没有复现，仍缺首轮逐帧对时证据。
- **回放。** 记录端 IMU 发布序号从 1 到 13,331，五处跳号共少 17 帧。跳号后首帧序号分别是 488、2710、7150、7152、9370，缺 6、6、3、1、1 帧。回放对齐后两次中断与跳号时刻相符。同期实机对齐后中断计数保持 0。本次临时记录器以单线程轮询，传感器订阅仅保留最近 5 帧，每 10 秒在同一线程刷新子进程清单。跳号集中在启动后约 10、20、40、50 s，最长回调间隔 46.87 ms。刷新耗时未单独测量，尚不能锁定唯一原因。不能据此把 17 帧算作飞控漏发。
- **归档。** [Jetson 同次备份目录](#auv2-bench-settings)下的 `clockdiag_tSQAlK/` 保留 `frames.jsonl`（含原始 CDR、接收墙钟、单调时钟和序号）、日志和 `review_mcap/review_mcap_0.mcap`。MCAP 与原始记录逐帧一致，SHA-256 为 `45a96ce02bcc98e5a06909c6a0b73be69dd588542fa483afabec52dcb64c6dfe`。

**结论。** 第二轮的实际输出在对齐后保持连续。第一轮失效原因尚未复现，第二轮回放不连续，且未覆盖两项都有效后的完整 60 s。第 4 步保留未通过记录。下一轮用独立记录进程，采集线程不做耗时检查，保留安全观察。按发布序号检查记录完整性，静置时从两项均有效开始另计 60 s，对照原始接收时间和实机有效位。

**设备号与实机记录**

- [默认配置](src/rov_bringup/config/auv2_estimation.yaml)中 `water_id: 5142033`，`dvl.enabled: false`。设备号由 I²C 总线、地址和驱动类型决定，重启或在同一口换同型号探头都不变。换艇或换口时先写 `0`，检查 `pressure_sources` 的设备号、外置标志、压力、采样时刻、温度和新增错误，再与 `air_device_id` 对照，确认后填实读值。已删除 `confirm_surface`。首帧有效外压按 101300 Pa 换算，断流保留固定基准。空气选源须为机内 `4028193` 且新鲜。`surface_first_us` 和 `surface_last_us` 现在为 0。外压感压面读数经 ESKF 观测门限后才可能形成有效深度。
- [状态消息](src/rov_auv2_estimation/msg/AuvEstimate.msg)用局部 Z 向下坐标系，姿态表示从机体 FRD 到该局部系的旋转。姿态有效时可读横滚、俯仰和相对偏航，绝对航向、XY、深度、对底速度各有自己的有效位。不要直接交给需要完整位置的四桨接口，不能据此宣布导航或控制就绪。
- 12 月 22 日 6C 回报 PX4 `672f8660e0`，构建时间为 12 月 18 日 17:12:48。16:57 的 `ms5837 status` 返回 `Not running`。只见机内 `4028193`，空气选源也为该设备。原构建没有输出原始压力或 `vehicle_air_data`。Jetson 上用同一提交和三路[附加 DDS 表](px4/auv2/msg/dds_topics.yaml)独立编译了带转发的固件。两路压力分别限 20 Hz，空气选源限 5 Hz。附加表不会自动启动驱动或 DDS。用户已确认外置探头为 MS5837-30BA。17:42 在这台飞控上执行 `ms5837 -X -b 2 start`，回报 `no instance started`。槽 1 原有 `CAL_BARO1_ID=5142033`，当时无该源实时数据，配置仍为 `water_id=0`。
- 12 月 23 日已用 QGC 安装三路转发固件。重启后同一台 `V6C000002` 的 `ver all` 回报构建时间 `Dec 22 2026 17:13:13`。新旧包的 Git 提交相同，核对时需同时看构建时间。QGC 刷新后 1,232 个已用参数与备份逐项相同。
- 此次实刷固件已另存到 Jetson 的 `/home/nvidia/Desktop/AUV2_Pixhawk6C_20261223/px4_fmu-v6c_default.px4`，SHA-256 为 `936d4f613a88f1e589edcc28e74e92468578589d5d617748b93a332fe4605569`。同名目录旁有可拷走的 ZIP，内含烧录说明、校验清单和三块板的核对单。只给逐台确认的 Pixhawk 6C（FMUv6C，板号 56）使用。先备份各自参数，核对上位机的消息版本。其他板的外压槽号和空气主源须单独确认。
- TELEM2 首次录制早于飞控客户端启动，四路均为 0 帧。随后约 36 s 的实包由 Jetson 两次独立解码，MCAP 和 YAML 单文件计数都是 972。`sensor_baro0` 有 721 帧机内原始压力，`vehicle_air_data` 有 180 帧，均来自 `4028193`。`vehicle_status_v5` 共 71 帧，全部上锁，`failsafe=false`，`pre_flight_checks_pass=false`。录包时外压驱动未启动，`sensor_baro1` 为 0 帧。该包未录 IMU，不能用于完整 ESKF 回放。
- 串口录制结束后，6C 在 I²C2 的 `0x76` 成功启动 MS5837。首个读到的 `vehicle_air_data` 改选 `5142033`，随即停驱动，空气源恢复为 `4028193`。停机后 `listener` 仍可读到旧外压，检查新鲜度时须看采样时间是否递增。
- 核对 `CAL_BARO1_ID=5142033` 后，外置 `CAL_BARO1_PRIO` 已由 75 调为 0。第二次启驱动时，运行期间 43 帧 `vehicle_air_data` 仍选机内。新鲜外压出现在实例 2，实例 1 是同一设备的旧帧。Jetson 监视器在录包前看到一条约 642 s 前的外压。该包共 1,302 帧，外压为 0 帧。当前固件只转发 0、1 两路，飞控同次开机内不要通过反复停启驱动恢复串口。
- 已复测通过的顺序为先核验机内实例 0 和已保存的外置优先级 0。本次普通重启后，只启动一次外置驱动，核对原始外压实例 1 的设备号 `5142033`、外置标志、时间递增，确认 `sensors_status_baro` 显示外置健康、未参与选源。再接通隔离的 TELEM2，检查时钟同步与上锁状态。
- 该次 31.202 s 实包共 1,468 帧，机内、外置各 625 帧，空气选源 156 帧全为 `4028193`，上锁状态 62 帧。外置约 19.99 Hz，最大采样间隔 65 ms，最大录入年龄 86.69 ms，错误计数全为 0。停止后临时模块和串口均已释放。该记录限空气中链路验收。录制时 `water_id` 仍为 0，未做浸水、调零或 ESKF 实测。对同一包作离线统计，第一组 10 帧的极差为 160 Pa。62 个不重叠的 10 帧组没有一组符合拟定的 80 Pa 稳定条件，详见[压力标定设计](docs/PATH_TRACKING_DESIGN.md#auv2-pressure-reference)。
- A50 目前只有标准化输入和观测更新，尚无厂商协议采集或对时实测。详见[总体设计](docs/PATH_TRACKING_DESIGN.md#jetson-estimation-plan)。

<a id="auv2-echo"></a>

### 18.5 笔记本到 Jetson 的八路意图回显

[接收程序](src/rov_auv2_manual/)仅依赖 Linux 和 C++17。可在 MEE 的 WSL 或 Jetson 上从 `Control_Sys_AUV` 根目录编译。以下用 Bash，仅监听本机回环。停止用 Ctrl+C。

```bash
out="$HOME/auv2-echo-build"
cmake -S ROV_Control/src/rov_auv2_manual -B "$out" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
cmake --build "$out" --parallel 2
"$out/auv2_manual_echo"
```

跨机联调时，先核对专用网线两端的单播 IPv4，按实际值设置 `JETSON_IP` 和 `LAPTOP_IP`。在 Jetson 本地终端用下面一行替代最后一行，防止断网时丢失本地记录。端口默认 TCP 17882。看到 `LISTEN` 和 `ECHO_ONLY` 后，笔记本客户端才开始连接。[逐帧协议、回中和停止](docs/PATH_TRACKING_DESIGN.md#auv2-manual)由两个窗口共同遵守。

```bash
"$out/auv2_manual_echo" --bind "${JETSON_IP:?}" --peer "${LAPTOP_IP:?}" | tee "$HOME/auv2-echo-$(date +%Y%m%d-%H%M%S).log"
```

只测接收程序时无需启动地面站。安装 GoogleTest 和 Python 3 后用下列命令。网络测试自行启动临时回环进程并结束。

```bash
cmake -S ROV_Control/src/rov_auv2_manual -B "$out" -DBUILD_TESTING=ON
cmake --build "$out" --parallel 2
ctest --test-dir "$out" --output-on-failure
```

12 月 22 日在 MEE 的 Ubuntu 24.04 x86_64 上，6 个 C++ 用例和 5 个 TCP 用例通过。两组 CTest 连续复跑 5 次均通过。已检查水平与垂直独立限幅、半帧超时、重复序号、单客户端、显式停止、重连回中和断链清零。没有 ROS 或飞控输入出口。同日在 `nvidia-desktop` 独立目录构建。首次环境限制导致本地套接字创建失败，获准用 `127.0.0.1` 重跑，6 个 C++ 用例和 5 个 TCP 用例通过。测试进程已退出。真实手柄和笔记本经网线到 Jetson 尚未联调。

12 月 23 日复核 MEE 工作区与前一日 Jetson 离线源码清单，48 个文件逐项一致。MEE 在 Ubuntu 24.04 重新构建，手柄 11 项、采样和估计 24 项、推力分配 8 项均通过。另用本机 TCP 回环按 `idle` 回中、`hold` 使能、单轴 +550 依次验证。左杆前推得到 T1–T4 各 +500，右杆前推得到 T5–T8 为 −500、−500、+500、+500，另一组均为零。摇杆仍偏转时松开使能，八路立即回显零。未回中再次按使能仍为零。数值均为相对指令的千分数。下一步按同样顺序跨机核对，真实停机须另测飞控输出。

12 月 24 日在 MEE 重新构建，6 个核心测试、5 个 TCP 回环测试通过。另用真实回显程序在本机模拟 1200 轮，覆盖初接按住、回中、正反方向、斜推、输入丢失与重新接管，最后收到同序号 `stopped` 和八个零。当时只验证了本机协议。见[笔记本客户端与艇端网关分工](docs/PATH_TRACKING_DESIGN.md#auv2-urgc-plan)。

<a id="auv2-wired"></a>

### 18.6 笔记本、Jetson 和八路输出的软件联调

**连接方式。** 笔记本网口与 Jetson 网口用一根网线直连，也可接同一交换机。建议笔记本设 `192.168.58.1/24`，Jetson 设 `192.168.58.2/24`，两端有线网口的网关、DNS 留空。若和现有网络重叠，一起换空闲子网并同步修改 `bind`、`peer` 和站端地址。只允许指定笔记本访问对应 TCP 端口。以下为配置示例，本轮未修改任何网卡。

笔记本主动连 Jetson。TCP 8810 接收艇况，17882 只回显八路归一化请求。17883 属于单独启动的动力服务，走普通 TCP，笔记本不用登记、配对或放证书。空跑与执行必须匹配。网页只连笔记本本地 URGC。ROS 2 留在 Jetson，串口只由一个 Agent 持有。滑翔机订阅、手动控制与日志不进入本链路。[接口、时限和停机顺序](docs/PATH_TRACKING_DESIGN.md#auv2-urgc-plan)

<a id="auv2-shm-network"></a>

**先接网线，再启动本机节点。** 建议等有线网口获得原定地址后，再启动串口 Agent、估计器、网关和观察端。若新开的 `ros2 topic echo` 看不到 `/auv2/state/eskf/estimate`，先区分发布者数量为 0、已匹配却无数据、数据到达但 `attitude_valid=false`。第一种先查 DDS 域、SHM、消息版本和进程启动前后的网卡状态。Fast DDS 2.14.7 [在进程内用 IPv4 地址计算本机标识](https://github.com/eProsima/Fast-DDS/blob/v2.14.7/src/cpp/utils/Host.hpp#L97-L111)，[共享内存寻址](https://github.com/eProsima/Fast-DDS/blob/v2.14.7/src/cpp/rtps/transport/shared_mem/SHMLocator.hpp#L44-L76)和[接收端筛选](https://github.com/eProsima/Fast-DDS/blob/v2.14.7/src/cpp/rtps/builtin/data/ProxyDataFilters.hpp#L33-L52)都用这个标识。旧节点运行期间网卡地址变化时，新观察端可能找不到旧节点。先恢复相同的网络条件再开一个只读观察端，保留旧节点做对照。勿在运行中清除共享内存。

**12 月 25 日原会话复查。** 有线口掉线时，新开观察端三次未匹配。用户接回网线、地址恢复后，13:04:25 仍见原进程，13:04:26 起再次订阅 22 s 仍未匹配，13:05:45 已查不到原进程。没有准确退出时刻，无法确定这次未匹配的原因。遇到相同现象，先核对观察窗口内发布进程是否一直在运行，再区分节点发现问题和估计器有效位。

**新版本构建。** `AuvEstimate` 消息定义变更，估计器和网关要一起重编。在已具备 ROS 2 Jazzy、对应 v5 消息、JsonCpp 与 GoogleTest 的 Linux 上，用新的 Bash 窗口从 `ROV_Control` 运行。检测到旧 v4 消息时输出包只建纯计算部分。下例指定 Jetson 的 v5 路径，MEE 要换成本机 v5 工作区。

```bash
source /opt/ros/jazzy/setup.bash
source /home/nvidia/auv2_deps/px4_ws_672f8660e0/install/local_setup.bash
pkgs=(rov_auv2_estimation rov_auv2_manual rov_auv2_gateway rov_auv2_output rov_bringup)
colcon build --paths "${pkgs[@]/#/src/}" --packages-select "${pkgs[@]}" \
  --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DAUV2_WITH_PX4=ON -DAUV2_ENABLE_PX4_OUTPUT=OFF
source install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=SHM
for pkg in "${pkgs[@]:0:4}"; do
  ctest --test-dir "build/$pkg" --output-on-failure || break
done
```

**纯软件复现。** 以下三条命令在三个独立终端分别执行。每个终端都在 `ROV_Control` 目录，先执行 `source install/setup.bash` 和 `export FASTDDS_BUILTIN_TRANSPORTS=SHM ROS_DOMAIN_ID=92`。选择空闲的非零域。不启动串口或实艇启动文件。

```bash
# 终端一，合成 IMU、两路压力、空气源、飞控状态和共同仿真时钟
python3 -B src/rov_auv2_gateway/test/sim_sensors.py --clock

# 终端二，订阅同一组测试话题
ros2 run rov_auv2_estimation auv2_estimation_node --ros-args \
  -p use_sim_time:=true -r __ns:=/auv2 -p config:="$PWD/src/rov_bringup/config/auv2_estimation.yaml" \
  -r /fmu/out/sensor_combined:=/auv2_test/imu -r /fmu/out/vehicle_status_v5:=/auv2_test/status \
  -r /fmu/out/vehicle_air_data:=/auv2_test/air \
  -r /fmu/out/sensor_baro0:=/auv2_test/baro0 -r /fmu/out/sensor_baro1:=/auv2_test/baro1

# 终端三，仅监听回环
ros2 launch rov_bringup auv2_gateway.launch bind:=127.0.0.1 peer:=127.0.0.1 origin:=sim use_sim_time:=true
```

Windows 在 `Underwater-Glider/station` 目录新开一个 PowerShell，按下列方式连接本机 WSL 的回环端口。需要已安装站端依赖的虚拟环境和 WSL 本机端口转发。打开 [本机状态](http://127.0.0.1:8000/api/v1/state)，或通过 `/api/v1/ws/state` 连续检查。若端口占用，同时修改网关的 `port`、`echo_port` 和站端的 `URGC_AUV2_PORT`、`URGC_AUV2_MANUAL_PORT`。

```powershell
$env:URGC_VEHICLE = 'auv2'
$env:URGC_AUV2_HOST = '127.0.0.1'
$env:URGC_AUV2_ID = 'auv2-lab'
$env:URGC_AUV2_ORIGIN = 'sim'
$env:URGC_AUV2_MANUAL = 'sim'
.\.venv\Scripts\python.exe -B -m groundstation
```

检查 `vehicle.model=AUV2`、`origin=sim`，对齐后深度约 0.10 m，绝对航向为空。模拟锁态每 15 s 切换，姿态和深度持续有效。检查 `auv_echo` 当前序号、四轴和八路回显。模拟器会主动插入 `lost`。退出时先在 Windows 后台按 Ctrl+C，查看艇端同序号 `stopped` 和八个零，再依次停止网关、估计器和数据源。只关浏览器不会停止后台。

**后续实物回显。** 两端同步、重新构建后，保持上锁，推进器动力和信号断开。按 §18.4 启动只读估计。另一终端加载同一工作区和同一 DDS 域，运行 `ros2 launch rov_bringup auv2_gateway.launch`。默认绑定 Jetson 的 `192.168.58.2`，仅接受笔记本 `192.168.58.1`，同时启动艇况和手柄回显。网卡地址需事先配置好。换网段时用 `bind:=` 和 `peer:=` 覆盖两端地址。只看艇况时加 `echo:=false`。

笔记本拉取地面站源码后，在 `Underwater-Glider` 根目录执行 `npm.cmd --prefix station/frontend run build`。首次安装按站端 `station/groundstation/README.md` 准备依赖。退出旧核心，双击 `station/URGC-AUV2.cmd`。插入指定槽位的 XInput 手柄，看到本地按键与 17882 的八路回显。用模拟输入时仍只连回显。新旧版本须两端一起更新。

**驾驶顺序。** 动力服务启动后，松开双肩和扳机、双杆回中。在首页「推进器」或「手柄输入」点「连接动力」并确认。等艇端就绪，LB 和 RB 同时按满 2 s。Jetson 先预送全零和心跳，再请求 Offboard、普通解锁。看见实际解锁后松开双肩并再次回中，再推杆或扣扳机。限幅默认 30%，解锁后可在「连接动力」旁输入 1–100 的整数，点「设定」生效。上锁再解锁沿用设定值，退出动力再连接恢复 30%。正常驾驶不需要一直按 LB。按 X 清零并请求上锁，保留连接。再开要重新回中并长按。网页点「退出动力」即请求上锁并断开，只自动恢复回显。上锁未确认时先核实飞控，不能从回显为零判断已经停转。

**执行边界。** [执行包](src/rov_auv2_output/)与网关分别启动。默认新构建只安装空跑程序。测试程序限非零域、本机回环、`/auv2_test/in/`，不安装。独立 PX4 程序在 MEE 的隔离网络里接模拟飞控跑通，见下文 12 月 26 日记录。它可以发出归一化逐桨请求、Offboard 心跳、切模式、普通解锁和上锁命令，不写飞控参数。现场还须核对 AUX、双向配置、中立脉宽和失联保护。软件回执与实物波形分开验收。

**独立空跑。** 先启动网关和空跑程序，再启动 URGC。后端不会在一次失败的操纵连接后自动重新接管。空跑可观察八路映射和保护判据，程序不创建电机指令和心跳发布者。下例使用本机回环，默认艇名 `auv2-lab`。空跑与上电脚本共用[本艇桨号和方向](src/rov_bringup/config/auv2_output.yaml)。在 `ROV_Control` 目录执行。这里只给空跑覆盖回环地址，不改实艇文件。

```bash
# 独立终端，已加载 v5、ROS 2 和工作区。与网关使用同一个本机域。
export FASTDDS_BUILTIN_TRANSPORTS=SHM
ros2 run rov_auv2_output auv2_output_dry --ros-args -r __ns:=/auv2 \
  --params-file "$PWD/src/rov_bringup/config/auv2_output.yaml" \
  -p bind:=127.0.0.1 -p peer:=127.0.0.1 -p port:=17883

# 另一终端观察本地诊断
ros2 topic echo /auv2/output/preview
```

- 空跑只用本机时钟，监听 `/fmu/out/vehicle_status_v5`。上面的纯仿真数据源只给 `/auv2_test/status`，不接入空跑程序。没有状态时应显示 `need_fresh_status`。不要为了出现 `active` 解锁实物。使用测试域的 `ctest --test-dir build/rov_auv2_output --output-on-failure` 可以自动模拟锁态，测试端只发到测试话题。
- 跨机时把 `bind`、`peer` 改成对应网口地址。站端保留艇号、主机和正确的艇况来源，选 `URGC_AUV2_MANUAL=dry`。只用 XInput 接口，固定模拟输入 `sim` 只接 17882。艇端没有发出任何 ROS 执行指令时，应看到 `published_kind=none`。
- 上锁状态来自独立的飞控话题。接管时核对 `armed_time` 和 `nav_state_timestamp`，若运行中任一变化，原杆量即撤销。端口探测不消耗接管机会。一次操纵退出后，服务会重新监听，新的网页确认、新鲜上锁状态和新的解锁手势缺一不可。未上锁可先接回动力会话按 X，无法直接接管。
- 空跑使用同一套状态检查，长按完成只提示 `dry_run`，不发飞控命令。实桨禁止用环境变量直接选 `execute`，只能在网页点「连接动力」。

**2026-12-24 本机验证。** MEE 的 Windows 后台连接同机 WSL。统一仿真时钟下连续 600.231 s 收到 11,764 个同序号应答和 11,997 份四组有效的艇况快照。模拟器主动插入 1,470 次手柄丢失，结束时确认 `stopped` 和八个零。前两次用墙钟驱动的模拟出现过间断，同时记录到 WSL 墙钟跳变。实艇时间检查保持原值。另一次证书空跑先探测端口，模拟手柄晚到，1.12 s 回中，1.141 s 收到首条回执，推杆、松手和 X 停止均符合预期，80 个回执均无实际发布。

| 检查环境 | 结果 |
|---|---|
| Jazzy，v5 测试消息 | 103 项通过。估计 62，操纵 11，网关 8，输出 22。输出组另连续四轮通过 |
| Jazzy，历史 v4 消息 | 91 项通过。仅验证兼容部分，不构建 v5 执行端 |
| Windows 站端 | 276 项通过。1 项符号链接测试因 Windows 权限跳过，在 WSL 单项补跑通过 |

本机对照和故障注入的详细记录保存在 MEE 工作区 `outputs/AUV2_20261224/AUV2_MEE_wired.json`。网线两端、真实手柄、Jetson 和 6C 的波形及停转还需单独验收。

<a id="auv2-jetson-services"></a>

**Jetson 上电待命（2026-12-25，本地模板，未安装）。** [systemd 模板](deploy/auv2/auv2@.service)调用[启动脚本](deploy/auv2/start_auv2.sh)。指定 `nvidia`、Jazzy、`px4_ws_672f8660e0` 和控制仓的 `install/local_setup.bash`，不依赖登录终端或 QGC。先按本节命令构建并核实路径。默认构建不产生实桨程序。

| 实例 | 上电时的行为 |
|---|---|
| `auv2@estimate` | 等待本机有线地址和串口可用，启动唯一的 Agent 与估计器。估计器异常时单独重启，保留串口。Agent 退出则重启整组。 |
| `auv2@gateway` | 同一网络条件下启动 8810 艇况与 17882 回显。两者中任一退出，整组重启。 |
| `auv2@output` | 启动后直接在 17883 监听，每次接入均需在网页确认。参数表缺失或有误、执行包未安装、当前构建未启用输出时退出，代码 78。重新启动不恢复上一次控制权。 |

有线方案等待本机 `192.168.58.2`，每秒核对一次非回环 IPv4 地址，连续约 10 秒不变才放行，无需笔记本响应。这个初值为 Wi-Fi 晚到预留时间，不能保证运行中换地址也能自动恢复。网口若未取得此地址，服务会在启动脚本里等待，不能只凭 systemd 显示 running 判定节点上线。封舱前要实测先上电后插网线、无人登录、注销再登录，核实地址与共享内存仍可用。无网线单独估计仍可手动用 §18.4 的原入口，同一串口不能重复启动。若系统有 `fuser`，脚本会等待当前用户可见的旧串口占用释放。部署前还须确认其他账户没有运行同一 Agent。

使用 `PartOf=` 和 `After=` 后，单独停止或重启估计服务时，已经运行的动力服务先退出，保留串口供上锁确认。单独启动估计不会开启动力。运行后若有线或 Wi-Fi 地址改变且节点互相看不见，先退出动力并核实上锁、隔离推进器，再一起重启**原先已启用**的服务。只装估计与网关时不要把 `output` 也写进重启命令。进程崩溃或硬件断链仍依赖飞控自身保护。

以下为后续安装步骤，本次没有在 Jetson 执行。先只启用估计与回显两个实例。

```bash
cd /home/nvidia/Desktop/main/Control_Sys_AUV/ROV_Control
sudo install -m 0644 deploy/auv2/auv2@.service /etc/systemd/system/auv2@.service
sudo install -D -m 0644 deploy/auv2/auv2@output.service.d/ordering.conf /etc/systemd/system/auv2@output.service.d/ordering.conf
sudo systemctl daemon-reload
sudo systemctl enable --now auv2@estimate.service auv2@gateway.service
journalctl -b -u auv2@estimate -u auv2@gateway --no-pager -n 40
ss -ltn | grep -E ':(8810|17882|17883) '
```

**执行参数统一在 MEE 维护。** [auv2_output.yaml](src/rov_bringup/config/auv2_output.yaml) 是唯一执行参数表。Git 同步到 Jetson 后，启动脚本直接读取检出目录的这份文件。它不会读取旧的 `/etc/auv2/output.yaml`、安装副本或叠加第二张方向表。正在运行的节点不会热更新。单独同步 YAML 无需重新编译，变更后应在动力隔离时重启相应程序。代码和服务模板的改动仍需分别构建和更新部署。

- 方向来自 12 月 25 日操作者在 QGC 对八路分别施加大于 1500 µs 的指令后报告的空气出流方向。以反向作为艇体受力，与 CAD 正向对照，T1 至 T8 的 `sign` 为 `[1, -1, 1, -1, 1, -1, -1, 1]`。保持 `PWM_AUX_REV=0`，仅由 `toMotors()` 补偿，勿在混控或几何中重复反向。水中方向和推力尚待核验。
- `limit_percent` 是每次连接动力时八桨共用的初始限幅，取 1–100 的整数，当前为 30。操作者解锁后在地面站改的值只在本次连接内有效，不回写这份文件。它限制电机指令的比例，不等于推力比例。替换板 AUX 为 1000–2000 µs，30% 时满杆约为 1350–1650 µs。
- `motor`、`sign` 按物理桨 T1–T8 顺序排列，分别填写 Motor 号和方向。换线、换桨或换飞控后按 §18.7 重新核对。
- 网络和艇号也在同一份 YAML。`peer` 是笔记本网口地址，换笔记本时把新电脑的网口设成同一地址即可。切换版本前先停止动力服务。实桨需要另行构建 `-DAUV2_ENABLE_PX4_OUTPUT=ON`。只有本次安装的 `share/rov_auv2_output/output_profile` 为 `AUV2/3 live` 才可加载，旧的可执行文件残留不会启用动力。
- 装好实桨构建后，用 `sudo systemctl enable --now auv2@output.service` 启动动力服务，以后开机自动待命。启动前先退出空跑进程，两者用同一个端口。日志出现 `AUV2 LIVE listen 192.168.58.2:17883` 即正常。操作员在网页确认前，程序不发心跳、电机或模式命令。停止部署先在网页退出并确认上锁，必要时独立隔离动力，再用 `sudo systemctl disable --now auv2@output.service auv2@gateway.service auv2@estimate.service`。更换飞控时先停用动力服务，按 §18.7 重新核对。

**12 月 25 日模拟结果。** MEE 使用 PX4 `672f8660e0` 对应的八种消息定义、Jazzy 和非零测试域构建五个包，10 组 CTest 通过。一次回环联调用站端 Python 的逐帧收发函数接 C++ 测试程序和模拟飞控，97 次应答依次完成 Offboard、解锁、X 上锁、再次解锁和退出上锁。模拟 RT 半行程与 LT 四分之三行程的垂直四路分别为 +0.10 和 −0.15，测试限幅取 0.2。另一次故意延迟解锁 ACK，期间模拟重新解锁。修正前旧回执能放行 0.2 的请求。把解锁和模式切换时刻的检查提前到等待回执阶段后，重新解锁、重新进入 Offboard 或再次上锁都会终止本轮，旧回执不能恢复出力。没有测电调。两份 XML 通过参数解析。另用模拟进程终止估计器，串口 Agent 保持原进程，估计器单独重启。停止模拟 Agent 后整组退出。服务模板通过 systemd 语法检查和 12 条模拟命令路径。两个临时 systemd 用户进程验证了停或重启估计时先退出动力，单独开估计不会拉起动力。WSL 隔离网内让第二个 IPv4 晚 2 秒出现，按部署设置的 SHM 收发对照从 0 条恢复为 5 条。另开 LOCALHOST 发现时两组均收到 5 条。结果限于软件模拟。实测同一目录连续进行 OFF、ON、OFF、ON 四次构建，二进制残留时安装标记仍跟随当前编译选项。Windows 的 346 项相关测试通过 345 项，符号链接用例在 WSL 单项通过。网页连接确认和退出接口使用本机 WebSocket、三条回环 TCP 和模拟艇端验证。执行包的 21 项状态逻辑、17 项模拟飞控测试包括首帧超时、上锁重试与配置表的八路符号检查。

**12 月 26 日去掉证书后复测。** 17883 改为普通 TCP，协议版本仍为 3，两端须一起更新。MEE 上操纵 14 项、状态逻辑 21 项、模拟飞控 17 项通过，实桨程序只做编译检查。Windows 地面站五组 162 项通过。站端真实的 `ManualClient` 在 WSL 回环直连 C++ 空跑程序，约 10 ms 收到首条回执，再次连接和退出确认正常。艇号、启动标识或模式不符，以及来源地址不是 `peer`，都不能接管。没有接实际网线、飞控和推进器。

**12 月 26 日地面站设定限幅。** 站端每帧末尾增加限幅请求，艇端回执末尾增加当前限幅，协议版本仍为 3，两端须一起更新。MEE 上操纵 15 项、状态逻辑 22 项、模拟飞控 18 项通过，实桨程序只做编译检查。Windows 地面站 332 项通过，1 项符号链接用例因 Windows 权限跳过。另用真实网页和后台接 C++ 测试程序与模拟飞控，从点「连接动力」走到改限幅。连接后为 30%，未解锁时网页置灰，绕过网页直接发给艇端也不采用。解锁后推着满杆改为 45、60、100、10，八路指令在 37–78 ms 内按新值变化。按 X 再解锁沿用设定，退出后重新连接恢复 30%。没有接实际网线、飞控和推进器。

**12 月 26 日去掉四个启动开关。** 参数表里的 `mapping_verified`、`neutral_verified`、`loss_verified`、`allow_output` 和程序里的对应检查已删除，实桨程序读到仓库参数表即启动待命。旧程序读新参数表仍以代码 78 退出，更新时须重新编译。MEE 上操纵 15 项、状态逻辑 22 项、模拟飞控 18 项通过。实桨程序首次实际运行，参数表不作任何覆盖，在与本机隔离的两端网络里由站端 `ManualClient` 从 192.168.58.1 接入 192.168.58.2，飞控按实艇话题名模拟。待命时心跳、电机和模式指令均为 0 条。连接后按住双肩 2.1 s 解锁，满杆为 ±0.30，改限幅、按 X 上锁、退出均正常。满杆时断开网线，两次均在约 135 ms 后不再有非零指令，155 ms 收到普通上锁请求。没有接实际网线、飞控和推进器。

<a id="auv2-prop-check"></a>

### 18.7 从手柄回显到实桨的检查顺序

本节把飞控配置、线束通断、引脚脉宽和实桨动作分开检查。12 月 25 日的[原板台架方案](#auv2-bench-settings)只适用于当时受检的 6C。之后替换板读回 `CA_R_REV=0`、`COM_OBL_RC_ACT=0` 和 AUX 1000–2000 µs。失联设置仍指向位置模式，原板验收不能转移。接推进器动力前按本艇逐项重验。后续遇到意外动作、停转不可靠或断线后自动恢复，先切断推进器动力，定位后复测该步。

**1. 先核对笔记本和 Jetson。** 在运行 URGC 的 Windows 笔记本接 XInput 手柄。按 §18.6 检查 8810 艇况和 17882 回显。手柄只动一个轴，反向推杆时对应符号全部反过来。表中每组从左到右依次为前右、前左、后右、后左，符号表示 [mix()](src/rov_auv2_manual/src/manual.cpp) 请求的桨力方向。垂直桨正推向上。

| 动作 | T1、T2、T3、T4 水平 | T5、T6、T7、T8 垂直 |
|---|---|---|
| 左杆前推，前进 | ＋ ＋ ＋ ＋ | 0 0 0 0 |
| 左杆右推，右转 | − ＋ − ＋ | 0 0 0 0 |
| 右杆前推，压艏 | 0 0 0 0 | − − ＋ ＋ |
| 右杆右推，右舷下沉 | 0 0 0 0 | − ＋ − ＋ |
| RT 上升 | 0 0 0 0 | ＋ ＋ ＋ ＋ |
| LT 下潜 | 0 0 0 0 | − − − − |

**回显和实际通道的区别。** 上表的符号对应艇体受力请求。以当前同号映射为例，左杆前推时页面的 T1–T4 都为正，Jetson 送到 Motor1–4 的指令依次为正、负、正、负。RT 上升时页面的 T5–T8 都为正，Motor5–8 依次为正、负、负、正。LT 下潜时四路取反。已用模拟飞控核对，仍需实测电调和水中受力。

两扳机按 RT 减 LT 生成线性的归一化升沉请求。两者同扣可以抵消，但不能用来通过解锁前的回中检查。叠加俯仰和横滚后，垂直组超限时等比缩小。物理推力曲线尚未标定。两杆回中、松开扳机时八路应为零。拔出手柄时撤销输出，断网后撤下旧值。无横移、定深或 PID。

按 §18.6 单独跑 17883 的 `dry`。核对艇号、启动标识、八路映射、上锁状态和超时原因，`published_kind` 必须始终为 `none`。保持上锁时不要求进入 `active`。12 月 23 日实测状态帧约 506 ms 一帧，程序默认 750 ms 过期。预送开始后如果漏一帧，下一帧约 1 s 才来，可能终止会话。记录实际间隔和 `status_timeout`，先查原因。

<a id="auv2-harness"></a>

**2. 先做一根从飞控到端子排的独立信号线束。** 如果正在通过 USB 读写参数，先等回读结束。下面的通断测量只针对从飞控、电调和供电板上完全脱开的线束。八台推进器自带电调，不用另装电调。作业桌上准备 6C 配套十针引线、标签、绝缘套、万用表和适合小插头的测试转接线。先把缆线两端拍照，记录端子排方向。

俯视，面向艇艏（声呐端）判断左右舷。每个位置都有一个水平桨和一个垂直桨。T 是桨号，S 是给这根信号线选定并贴在端子排上的编号。S1 可以选在任何一对已测通、与别路隔离的空端子上。

| 位置 | 水平桨 → 信号端子 → AUX → 6C 针号 | 垂直桨 → 信号端子 → AUX → 6C 针号 |
|---|---|---|
| 前右 | T1 → S1 → AUX1 → 2 | T5 → S5 → AUX5 → 6 |
| 前左 | T2 → S2 → AUX2 → 3 | T6 → S6 → AUX6 → 7 |
| 后右 | T3 → S3 → AUX3 → 4 | T7 → S7 → AUX7 → 8 |
| 后左 | T4 → S4 → AUX4 → 5 | T8 → S8 → AUX8 → 9 |

以 T1 为例，先做第 2 脚到 S1 的一段。**这一轮的终点是八根线都贴好号并通过通断检查，电调侧仍断开。**

1. 先在前右水平桨的电缆及舱内对应端各贴 T1。查厂家线序，将电调的信号输入 SIG、信号参考地和动力正负分开标。若穿舱后无法辨认线号，先对可独立断开的延长线逐根查通断。不能用蜂鸣档隔着电调猜哪根是 SIG。
2. 断开动力电池、外部供电和 USB，排除经 TELEM2、供电板等连接的回供。线束两端从设备脱离。用直流电压档确认待测线路无电，黑表笔接 COM，红表笔接 V/Ω。切到[通断档](https://www.fluke.com/en-gb/learn/blog/digital-multimeters/how-to-test-for-continuity)，先短接表笔确认蜂鸣和表笔电阻，分开应显示开路。
3. 在已隔离的绿色端子排上，一支表笔固定在空端子 A，另一支逐孔找出只与 A 连通的另一端 B。确认它们与其余七路、电源和地绝缘后，两侧都贴 S1。若整排相通，这是公共母线，不能用来分八路信号。不要按照片中端子的左右、顺序或颜色推断连接关系。
4. 在 [Holybro 6C 针脚表](https://docs.holybro.com/autopilot/pixhawk-6c/pixhawk-6c-ports)中找 **FMU PWM OUT（AUX）**，按插头定位键和板上标识确定 1 脚，注意从线尾和接合面看顺序相反。十针线束的 2 脚接 S1 的 A 端。用转接线测 2 脚到 S1 的 B 端，应稳定导通，电阻接近表笔短接值。轻动线束时读数应稳定。2 脚到 1、3–10 脚及其他信号端子均应开路。不要用粗表笔撑开插头簧片。
5. 同样完成 3–9 脚到 S2–S8。每一脚逐一核对所有八个端子，记录实际线号，只有同号的一路导通。T1/T3 在当前混控中始终同值，T2/T4 也是，即使接反也看不出回显差别。
6. 确认电调为支持 3.3 V 信号的[普通共地 PWM](https://docs.px4.io/main/en/peripherals/pwm_escs_and_servo) 且有独立信号地时，10 脚引到信号地端子，各电调的信号地分别回到这里。信号和参考地邻近走线。若只有一根控制线、带隔离输入或另有 BEC 输出，先查该款电调的输入接法，避免把动力回流引入飞控。1 脚独立绝缘。动力正负只走独立配电回路。
7. 做完后把 **S1–S8 的电调侧留空**，十针插头先不插飞控。第 4 项量波形时再断电插入飞控，电调继续隔离。波形通过后才在第 5 项断电接上 T1 的 SIG 和参考地，按单桨顺序试验。

**参数备份。** 单独给飞控供电。在 [QGC 参数页](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/setup_view/parameters.html)选右上角 Tools → Refresh，等下载完整后选 Tools → Save to file。按飞控编号和日期分别备份三台 6C。只导出文件，不在单项编辑框保存。换板、换固件或改参前重新读取。不可把包含传感器标定的整表移植到其他飞控。

<a id="auv2-6c-readback"></a>

**AUV2 这台 6C 的改前基线（2026-12-24）。** Jetson 通过已连接的 QGC 重新下载，19:19:41–19:19:42（UTC+8）收到索引 0–1244。导出文件 `AUV2_6C_QGC_LIVE_20261224_191941.params` 的 1,245 个名称、类型及 32 位值均与本轮回传一致。下表保留 24 日的读数和当时的验证计划。25 日的实机记录见[隔离台架](#auv2-bench-settings)。

| 检查项 | 本机实读 | 下一步与通过条件 |
|---|---|---|
| 输出功能 | `PWM_MAIN_FUNC1…8` 依次 101–108，`PWM_AUX_FUNC1…8` 全 0 | 24 日 Motor1–8 只分给了 MAIN。迁移后要确认每个 Motor 只在同号 AUX 出现一次。电调隔离，逐通道量到唯一对应的引脚。 |
| AUX 停转 | 八路 `DIS=1000`、`MIN=1000`、`MAX=2000` µs，`CENT=FAIL=-1` | 禁用的通道由驱动关闭。只改功能分配会留下 1000 µs 的上锁值，而双向电机正常工作时零请求按上下限中点算得 1500 µs。先完成第 3 项，再让上锁、启动过渡、回中和失效都满足实测停转条件。 |
| 频率与方向 | 两组 `TIM0…2` 均为 400 Hz，AUX 反向掩码 0，MAIN 为 252。MAIN 下限、上限、上锁值分别为 1100、1900、1500 µs | 以本批电调支持范围和实测结果选频率与端点。保留原始接线记录，逐桨确认方向，不能照搬 MAIN 第 3–8 路的反向设置。 |
| 双向命令 | `CA_R_REV=0`，`THR_MDL_FAC=0` | [Jetson 输出节点](src/rov_auv2_output/src/output_node.cpp)在直通消息中置 `reversible_flags=0x00ff`。PX4 自己分配时另取双向标志。分别测接管前后、零值、负值和无效值，防止控制来源切换时改变零位含义。 |
| 机型与失联 | `SYS_AUTOSTART=4001`，`CA_ROTOR_COUNT=8`，八根轴均为 (0, 0, −1)。`COM_OF_LOSS_T=1` s，`COM_OBL_RC_ACT=0` | 四旋翼 X 型的配置与本艇四水平、四垂直布局不同。失联时飞控先尝试位置模式。先明确丢失推力时艇体的浮沉与回收条件，再选保护动作，验证最终模式、脉宽和复联后保持停转。 |
| 传感器与链路 | `UXRCE_DDS_CFG=102`，`SER_TEL2_BAUD=921600`，`CAL_BARO1_ID=5142033`，`CAL_BARO1_PRIO=0` | 本轮保留。按 §18.4 核对外压持续更新、机内空气源仍为 4028193。飞控的外压偏移与 Jetson 的 101300 Pa 深度参考各自记录。 |

**桌上静止时的角度。** 本机 `SENS_BOARD_ROT=0`，`SENS_BOARD_X_OFF=-4.208213°`、`SENS_BOARD_Y_OFF=-8.308871°`、`SENS_BOARD_Z_OFF=0°`。PX4 已将安装补偿应用到送往 Jetson 的 IMU 数据。假设飞控板水平静止，按这组补偿计算，静止对齐得到横滚约 +4.25°、俯仰约 +8.29°。刷新前后 10 秒内，QGC 日志中 1,000 帧飞控姿态的中位数为 +4.50°、+8.21°。装艇后以艇体基准面独立找平，核实箭头方向、固定角和读数，再决定是否重做[水平校准](https://docs.px4.io/main/en/config/level_horizon_calibration)。不要在 ESKF 或地面站再减一次开机角度。[本版 PX4 的传感器与输出处理](docs/PATH_TRACKING_DESIGN.md#auv2-px4-readback)

**预检要看模式。** 同一时窗 QGC 显示 Hold、未就绪，飞控姿态有效，水平位置无效，水平位置控制和遥控接收机的健康位异常。当前多旋翼 Hold 要求水平定位。后续按[本版 Offboard 条件](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/commander/ModeUtil/mode_requirements.cpp#L182-L185)分别检查角速度、姿态、直通控制心跳和其余预检。不要为通过 Hold 检查伪造位置或跳过飞控保护。

<a id="auv2-bench-settings"></a>

**12 月 25 日隔离台架改参顺序。** 11:21:10–11:21:11（UTC+8）经 Jetson 已连接的 QGC 刷新。同一块 6C 的 1,245 项参数与 24 日逐项一致，已在板端保存原值。保持上锁、MAIN 和 AUX 均未接执行器、推进器无动力，各步只改目标项、分组回读。任何不一致都先保持隔离查清。1–8 表示逐个编号，本表不用于整表导入。

| 次序 | 原值 | 台架设置和复核方法 |
|---|---|---|
| 1. 先统一上锁值 | 八个 `PWM_AUX_DIS` 均 1000 µs | 逐路设为 1500 µs。保留 `FAIL=-1`，本版 Motor 终止时默认取 DIS。两者都需要示波器确认。 |
| 2. 双向电机 | `CA_R_REV=0` | 八个 Motor 均双向，对应低八位为 1，十进制 255。保留 `PWM_AUX_REV=0`，逐桨实测后再核方向。 |
| 3. 失联 | `COM_OF_LOSS_T=1`、`COM_OBL_RC_ACT=0` | 台架保留 1 秒并将动作设成 7（Disarm）。此项监测 Offboard 信号，无法直接检测笔记本手柄是否失联。 |
| 4. 释放旧功能 | `PWM_MAIN_FUNC1…8` 依次 101–108 | 全部设为 0，确认没有重复占用后再做下一步。 |
| 5. 分配新功能 | `PWM_AUX_FUNC1…8` 全 0 | 依次对应 101–108。当前 [PWM 驱动](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/drivers/pwm_out/PWMOut.cpp#L241-L289)会在运行中首次给空通道分配电机时设置 MIN/MAX 为 1100/1900 µs。检查这 16 项及 DIS、FAIL、定时器，不能只看功能编号。 |
| 6. 独立检查安装角 | `SENS_BOARD_X_OFF=-4.208213`、`SENS_BOARD_Y_OFF=-8.308871` | 仅当检查单独水平放置的板子时，可清除旧 X/Y 偏角。正式装艇按下节调平，基础朝向和 Z 偏角单独处理。 |

机架预设、原生分配几何和 400 Hz 配置在本轮单独记录。切换机架可能一并改变其他默认值。Jetson 直接分配逐桨命令，先验证失联不会切回不匹配的原生控制；频率和停转区必须与内置电调实测相符。拟恢复时，先保持隔离，禁用新分配的 AUX，回读后恢复其余改过的项，再恢复 MAIN。按当次备份检查所有连带变化，特别是驱动自动写入的端点。

**同机写入与回读（12 月 25 日）。** 先把八路上锁值设为 1500 µs、八路电机设为双向，失联动作设为上锁。释放 MAIN 后，MAIN 和 AUX 的 16 个功能位均读到 0，然后逐个分配 AUX1–8。八个 Motor 各占一个同号 AUX，功能号 101–108。分配后 DIS 仍为 1500 µs，驱动自动将八组 MIN/MAX 改成 1100/1900 µs。双向零请求的理论中点与上锁设定相同。12:33:52 回读 X、Y 均为 0，Z 偏角与基础朝向保留 0。共收到 28 项定向修改和 16 项驱动自动修改的参数回传。实测引脚波形、停转区和断链动作仍待核验。

**整表检查。** 原值 `before.params`、改后全表 `after.params`、差异 `diff_124854.txt` 和复核记录 `verification_20261225.txt` 在 Jetson 的 `/home/nvidia/auv2_deps/verification/AUV2_6C_bench_20261225_112110_gy8uqr_t/`。原值 11:21 从同一块飞控重新取得。改后 12:48:54 再从飞控刷新，前后各 1,245 项，只变更了上面 44 项。飞控报告自动保存开启，最后一次自动保存约为 12:33:49，与最后一项修改相符。测试过程中没有重启飞控或驱动推进器。下一次冷启动保持动力和电调信号断开，复查参数和上锁波形。

<a id="auv2-level"></a>

**同一块 6C 的单板对照。** 清零前（12:33:07–17）飞控横滚、俯仰中位数分别为 +4.53°、+8.19°。只清除旧 X、Y 偏角后，12:36:00–10 分别为 +0.27°、−0.08°，12:53:42–52 复核为 +0.26°、−0.09°。上述数据均为 QGC 日志中的 PX4 姿态。旧安装补偿是这次静放倾角的主要来源。桌面未用水平尺独立找平，不能把余下的零点几度当作传感器误差。

**用 QGC 做安装调平。** 飞控先把加速度、角速度转到艇体坐标，Jetson 再用静止比力对齐。单独检查平放的飞控时，在 QGC「参数」中记录 `SENS_BOARD_ROT` 和三个 `SENS_BOARD_*_OFF`。针对本机原有的 X、Y 旧补偿，清零可观察板子本身的读数。正式装艇时采用以下步骤。

1. 飞控固定好，艇艏方向和飞控箭头的实际关系已知。推进器隔离，飞控上锁。把艇体放在不会滚动的支架上，用水平尺沿艇体基准面纵向、横向分别调平。以设计零姿态的基准面为准，不能靠圆筒外壳或桌面目测。
2. 在 QGC「载具设置 → 传感器」先查 Autopilot Orientation。飞控正面朝上、箭头朝艇艏时通常为无旋转。若横装、反装或倒装，先按真实朝向处理，按界面要求重启。水平校准不负责修正朝向。
3. 等姿态稳定，点 [Level Horizon（水平校准）](https://docs.px4.io/main/en/config/level_horizon_calibration)，保持整艇静止，点 OK 并等完成。该版本会[考虑原有补偿并计算新的 X、Y 偏角](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/commander/level_calibration.cpp#L59-L178)，执行前无需手动清零。这里不做六面加速度计标定。
4. 回读参数。用新一轮上锁静止对齐核对 QGC 和 URGC，旧估计会话有更改前的历史。重新放回水平基准时两端应接近零，抬艏时俯仰为正，右舷下沉时横滚为正。记录水平尺、QGC 和 Jetson 三方读数。若方向错误先查安装方向，不在显示端抵消。

**3. 先测单个内置电调。** 确定厂家允许的满充电压、输入电平、PWM 频率、上电时序、中立区和失信号行为。商品页的串数与电压范围不一致。四桨曾用的 1500 µs 和卖家提到的 ±50 µs 都不能作为这批电调停转保证。确认独立切断动力的开关、限流与过流保护可用。单台推进器固定在有防护的水中台架，其他七台信号与动力断开，飞控不接这台电调。用已核对波形的独立信号源，记录上电静止、正反起转点、回中停转、断信号及恢复表现。手和线缆远离叶轮，换线前停机并断电。先得到可靠的停转范围和方向，完整推力标定可另做。

**4. 6C 只接测量仪器。** 电调全部隔离。先对照当次全表核实 Motor1–8 只分配给 AUX1–8 一次，断电再上电回读。示波器或逻辑分析仪使用兼容 3.3 V 信号的输入，以 10 脚为信号参考，分次检查 2–9 脚。记录上锁、失效、双向、限幅、频率和启动瞬态。400 Hz 对应 2.5 ms 周期，核对周期和高电平时长时分别读数。八路同为中立时无法区分号位，后续须用独立通道检查，再测实际控制链。按 [PX4 执行器检查](https://docs.px4.io/main/en/config/actuators)隔离桨叶风险。不要用四桨 `motor_probe` 或跳过预检。

<a id="auv2-qgc-signal-test"></a>

**用 QGC 查线序和脉宽。** 这一步可在拿到电调资料前单独完成。八台电调的信号和动力均断开。飞控断电时接好已测通的 AUX 线束和仪器，在端子排 S1–S8 测量，[十针插头](https://docs.holybro.com/autopilot/pixhawk-6c/pixhawk-6c-ports)的 1 脚单独绝缘。只给飞控供电，经 USB 连接 QGC。保持上锁，不运行 Jetson 执行程序。先录启动波形，稳定后逐路核对预期的 400 Hz、1500 µs 上锁值。进入「载具设置 → 执行器 → Actuator Testing」，按[官方测试要求](https://docs.px4.io/v1.18/en/config/actuators#actuator-testing)排除桨叶风险。启用滑块，只小幅移动 Motor 1，确认仅 S1 脉宽变化。关闭测试开关，确认恢复上锁值，再按同样方法核到 Motor 8。不要动全电机滑块或自动分配。遇到无响应、错路、多路联动或未恢复，关闭测试并保留波形，查明原因前不要解锁或接电调。

**滑块的停转位置。** [实装 PX4 的 Motor 测试范围](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/control_allocator/module.yaml#L655-L666)是 0 到 1，底部另有退出测试的吸附区。[QGC 5.1.5 滑块](https://github.com/mavlink/qgroundcontrol/blob/v5.1.5/src/AutoPilotPlugins/PX4/ActuatorSlider.qml#L37-L77)松开鼠标后仍周期发送。[飞控上锁时也能响应测试](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/commander/Commander.cpp#L1834-L1842)，[实际转换取决于当前双向位](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/lib/mixer_module/actuator_test.cpp#L75-L84)。不可把滑块中间当停转，也不能靠这组滑块验证负指令。QGC 只核对单路输出。另用无负载执行链核对下表的反向、回中及失联，不能拿回显或 QGC 测试代替。

| 条件 | 示波器或逻辑分析仪要记录的结果 |
|---|---|
| 冷启动、上锁、进入和退出 Offboard、零请求、松开双肩后回中 | 频率、脉宽、瞬态，逐路核对电调已验证的停转条件 |
| 分通道、双杆、两扳机和组合输入 | 脚号、正负方向、上下限，其他通道无意外动作 |
| X、网页退出、拔手柄、断网、程序正常退出 | 记录锁态、最后非零输出、回到停转的时间和波形。X 正常上锁后连接仍在，网页退出断开执行连接 |
| 进程被强制终止、TELEM2 失联、Jetson 断电 | 不依赖软件送出中立尾帧，观察飞控自主处理和链路恢复后是否继续保持停转 |

X 正常上锁后保留连接与已建立的心跳。关网页、退出或异常终止都会撤销出力权限。仍持有输出时，程序尝试发五帧中立。普通上锁被拒绝、程序被强杀和链路断开时，必须分别核实飞控的实际锁态与 [Offboard 失联动作](https://docs.px4.io/main/en/flight_modes/offboard)。还要测无 QGC 和遥控接收机时的解锁检查、飞控自动上锁及未判定着陆时的普通上锁。150 ms 是软件输入超时，不能据此推算实际停桨时间。

[输出节点](src/rov_auv2_output/src/output_node.cpp)默认不构建实机程序，每轮动力连接都要在网页确认。空跑和回显都不能证明引脚输出。保持电调信号和动力断开，运行实桨程序接飞控，用示波器或逻辑分析仪核对上表，通过后再接电调。

**5. 单台接回艇上，再分组。** 波形通过后，水中固定艇体，先只接一台的信号和动力，其余七台物理隔离。限幅是八桨共用的一个数，不能用来隔离单路。逐台核对桨号、实际推力方向、回中、断信号和重新上电，反向只在一个位置补偿。再按水平四桨、垂直四桨、八桨系留的顺序检查方向、电压跌落、电流、重启和急停。每组先确认能停再增加负载。八桨首轮只验低幅开环，姿态基准和深度实测另验。
