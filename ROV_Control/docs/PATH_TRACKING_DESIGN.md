# 路径规划与轨迹跟踪：从水平到点到 MPC

八桨先做[地面站手柄开环](#auv2-manual)，首个自动闭环用 Jetson PID。艇端已有独立回显程序，估计器已用[固定参考气压](#auv2-pressure-reference)。URGC 已接入艇况显示和回显重连，显式压力标定待接。当前验证见 [README §18](../README.md#auv2-offline)，接线与无负载检查见[实桨计划](../README.md#auv2-prop-check)。

以下为 2026-12-03 的 Hippo 仿真进度。三个代码批次已交付；§7.6编译求值补充后，当前用100ms周期、1.5s预测完成可见Gazebo输出闭环：名义末窗2.97mm，限桨首次超期停止、复跑2.64mm。当前运行取舍及实机接续见§7.7，操作与结果见README§17.7。原20Hz/JIT对照保留于§7.6及README§17.6；时序可靠性、同任务PD比较与目标机验证待完成。模型/RK4见§7.3，优化与数值闭环见§7.4，ROS执行管理见§7.5。视觉融合设计见§13.13–13.18；真机自动闭环尚未实现。

## 1. 系统目标

向 `/<vehicle>/goal` 发布一次 `PointStamped`，机器人在水平面到达该点并进入容差保持。坐标原点取本节点收到的第一条有效 Odometry，x 沿当时机头的水平投影、y 向左、z 向上；之后固定。它是软件启动原点，不声称等于真实硬件通电瞬间。完整重启重新建立，故障复位保留。

当前是 Gazebo + 自研 C++ 控制器的软件在环，没有 PX4 固件在环。状态由真值桥提供，不是 VINS/INS 融合验证。目标 z 必须为0，表达“只请求水平运动”；深度不闭环。真实浅池下视 AprilTag、相机/镜头/防水合计2500元内的需求保留到后续真实设备验证。

## 2. 整体架构与复用边界

- `rov_control_core`：Eigen/C++17 纯计算，无 ROS 时钟、话题或文件读写。
- `rov_control_ros`：状态适配、home、回调、运行保护、命令和显示发布。
- `rov_bringup`：XML `.launch`、YAML、RViz。
- Hippo 初期验证使用 USTROV `b1208e50becb9f74d4d0dcd8637ac11e73d3672a`，复用世界、原 Hippo、浮力/水动力/推进器插件、状态桥和 TF。12 月 17 日核对的控制仓 `ea7bab9` 固定 USTROV 子模块为 `f22f647`。
- 新入口直接 include `spawn_vehicle.launch.py`，不 include 会启动 mixer 的 `spawn_hippocampus.launch.py`。四路物理分配由自己的 `HippoAllocator` 完成。
- 原预览和 C1 probe 仍各自保留，不能与到点节点同时控制同一实例。原 geometric 姿态库、未实现的 PathFollower、旧 pitch_mpc、PX4、相机不接入这次闭环。

```text
PointStamped(home) → onGoal → HomeFrame::toWorld → PlanarTracker::setGoal
Odometry → onOdometry → StateAdapter::convert → RobotState
YAML → loadConfig → PlanarConfig / 运行监测阈值
/clock → ROS时间增量 ──────────────────────────┐
wall 20ms → onTimer → checkState/checkGraph   │
  → PlanarTracker::update(state,dt) ←─────────┘
    制动 → 转向 → LinePathPlanner + QuinticTrajectory
    sample + projectProgress → 纵向PD/前馈 + LOS航向 + 姿态PD
  → TrackingOutput(Fx, Mx, My, Mz)
  → HippoAllocator::allocate → ActuatorControls(前4路，后4路零)
  → thruster_command → 外部bridge → Gazebo推进器/机体
  → 新Odometry → 下一控制周期
参考/实际轨迹/目标/home/误差/控制量 → RViz、diagnostics、rosbag
```

## 3. 运行流程、时钟与失效边界

```text
WAIT_STATE → READY → 发布有效目标 → BRAKING → TURNING → TRACKING → HOLDING
运动中换目标 → BRAKING → 重新转向/规划
HOLDING 偏离5cm → BRAKING → 再接近
stop → STOPPING(有限归零) → READY
状态/时序/输出源异常 → FAULT(锁存、归零)
恢复数据 + reset_fault → WAIT_STATE → READY → 需要重新发布目标
```

- BRAKING：前向速度阻尼，水平速度<0.015m/s、|yaw角速度|<0.08rad/s连续0.25s才转向；已在目标圈内则直接保持。
- TURNING：速度阻尼仍在，航向误差<0.04rad、|yaw角速度|<0.08rad/s、水平速度<0.02m/s连续0.3s后，从当前实测位置规划。
- TRACKING：五次参考到终点后，水平误差<0.025m、速度<0.015m/s连续0.75s才报告HOLDING。参考结束和实际到达分开判断。
- HOLDING：沿最终朝向抑制纵向漂移；横向没有直接推力，超过0.05m重新接近。不承诺横流中精确悬停或任意扰动下收敛。
- ROS dt 推进参考，wall timer 检测停顿。状态年龄、接收/时钟停顿、最大正dt均由YAML指定，dt上限仅在ROS层检查。实际速度/倾斜/角速度/深度漂移也从YAML读取，0可关闭对应运动监测；原0.5m/s硬阈值已移除。单帧坏/重复/乱序Odometry被丢弃，不刷新有效接收时间；持续无有效反馈才按超时停止。时间倒退、活动盒越界仍归零并锁存FAULT。
- 任务时限由mission_timeout_s指定，0关闭；保持期间不按任务超时退出。实际电机话题多发布者每1s检查，接受目标前再查。订阅者是否已发现、节点叫什么名字、无关setpoint话题均不作为许可条件；ROS图检测不是分布式互斥锁。
- 故障/stop立即发零并补发0.5 wall秒；随后释放输出权限。正常SIGINT/SIGTERM在ROS context有效时完成归零。强杀/崩溃不能保证此路径；新入口无上游mixer watchdog，因此仅用于仿真，真机需独立下层看门狗。

## 4. 数据结构与接口约定

| 类型 | 坐标/单位、内容 | 谁创建、谁消费 |
|---|---|---|
| RobotState | p_W[m]、v_W[m/s]、q_WB、omega_B[rad/s]、stamp_ns | StateAdapter → tracker/运行检查 |
| HomeFrame | origin_W；q_WH只含初始yaw | 首条有效状态 → 目标转换、局部里程计、静态TF |
| PlanarConfig | 活动盒、速度/加速度、PD/前馈、姿态增益、容差/超时 | YAML + 名义模型常量 → tracker |
| LinePath | p0_W、单位方向、长度L | planFrom中的LinePathPlanner → 时间轨迹/投影 |
| ReferenceSample | s/v_s/a_s、p_W/v_W/a_W、期望姿态 | QuinticTrajectory::sample → 控制/显示 |
| ProgressState | 实际s、沿线速度、未裁剪投影及横向误差 | projectProgress → 纵向控制、LOS |
| TrackingOutput | Fx[N]、torque_B_Nm、参考、误差、阶段、限幅 | update → allocator/诊断 |
| AllocationOutput | 单桨物理力[N]、8槽油门、缩放系数、分配后wrench | allocate → ROS消息/诊断 |

W=`map`，B=`vehicle/base_link`，H=`vehicle/home`。q_WB把机体系转到世界系；Odometry的twist在B，适配器执行v_W=q_WB*v_B。目标转换为p_W=p_home_W+R_WH*p_H；当前姿态变化不改变R_WH。只改frame字符串不算坐标转换。

目标QoS为reliable/volatile，防止节点重启重放旧目标。目标是持续任务，header.stamp不用于过期检查；反馈Odometry仍必须满足时效要求。错误frame、非零z、非有限数、越界目标被拒绝并保留原任务；重复同一XY目标不重置轨迹。

Path为显示消息，不包含完整速度/加速度；控制直接调用C++轨迹对象。planned_path/actual_path/home/accepted_goal保留最新消息供晚启动的RViz读取，诊断/显示名义10Hz；actual_path最多2000点。odometry_home的twist仍在B；当前真值零协方差直接保留，真机非零协方差需完整变换。

## 5. 算法与中间量

### 5.1 直线路径与五次时间轨迹

空旷凸活动盒中，p(s)=p0+d*s，d=(p1-p0)/L。两个端点在盒内才能建立路径；不包含地图、A*、RRT或障碍避让。

令τ=t/T，h=10τ³−15τ⁴+6τ⁵：s=Lh，v=L/T*h'，a=L/T²*h''。时间取
`T >= max(Tmin, 1.875*L/vmax, sqrt((10*sqrt(3)/3)*L/amax))`，启用jerk限制时再加对应项。参考从静止出发、以零速度/加速度结束。运动中换目标先制动，因此不将旧的非零参考速度硬拼到新轨迹。

### 5.2 纵向PD与航向

实际进度s=d·(p−p0)，v_s=d·v_W。控制为
`Fx = m*a_ref + d_surge*v_ref + kp*(s_ref−s) + kd*(v_ref−v_s)`。

当前名义m=2.31kg、d_surge=5.39N/(m/s)，kp=4N/m、kd=4.5N/(m/s)，均可配置，属于当前模型近似而非真机辨识。结构体缺省vmax=0.08m/s、amax=0.06m/s²；当前用户YAML为0.8m/s、0.6m/s²，Fx请求仍裁至±1.5N。配置加载成功不代表实际可达峰值速度；例如0.8m/s的名义阻力项约4.31N，已经超过1.5N限幅。

路径左法向n=(-sinψ_path,cosψ_path)，横向误差e_y=n·(p−p_projected)。LOS航向修正为`clamp(-atan2(e_y,0.20),-0.6,0.6)`，即位于路径左侧时向右偏头。航向差大于0.3rad时冻结参考时间并制动。该策略围绕近对准工况实现，不提供横流/强扰动的稳定性保证。

roll/pitch目标为0，yaw目标为路径航向加LOS修正。`M=Kp*[-roll,-pitch,wrap(yaw_des-yaw)]−Kd*omega_B`，然后逐轴限幅。wrap处理±π，身后目标可转向；节点拒绝大倾斜，避免将小倾斜欧拉反馈泛化成全姿态控制。默认Kp=[.035,.05,.10]，Kd=[.028,.06,.08]，力矩上限=[.006,.025,.025]N·m。

### 5.3 原Hippo物理分配和死区逆映射

令a=0.097/√2m，每台物理正推力f_i均定义为沿body+x。由力臂r×F及桨反作用力矩，

```text
[ Fx ]   [ 1     1     1     1   ] [f0]
[ Mx ] = [-.01  +.01  -.01  +.01 ] [f1]
[ My ]   [ a     a    -a    -a   ] [f2]
[ Mz ]   [-a     a     a    -a   ] [f3]
```

固定满秩矩阵在构造时求逆；max_thruster_command配置电机限幅（缺省.4，归一化接口范围(0,1]），转换成单桨推力上限后四路同比缩小以保留wrench方向。上游单桨曲线为`F=max(0,.003313*n²+.1086*n−.8576)`，n=50*|油门|。解正根得到期望物理力所需油门；物理力趋近0时油门趋近约.13154的死区边缘，精确零力返回零。最后乘电机符号[-1,+1,-1,+1]，后4槽置零。发送端只检查有限值与归一化接口范围，不重复配置限幅。

这是对已核验仿真曲线的静态逆映射，不修改原插件；未消除真实推进器滞后、换向、电压与水流影响。不要再把该输出交给normalized mixer。ROS端一条消息装8槽，外部bridge仍逐路转发Gazebo消息，不能称端到端原子执行。

## 6. 文件、类与函数级调用

路径相对`src/`；头文件在包的`include/<包名>/`，实现位于`src/`。

| 文件 | 函数：输入 → 输出；内部状态/调用者 |
|---|---|
| core/types.h、result.h | 已有共享状态/限制/参考与显式错误；value只能在ok后读取 |
| core/planning/line_path.h/.cpp | plan(PlanRequest)→LinePath；projectProgress(path,state)→ProgressState，无内部运行状态 |
| core/planning/quintic_trajectory.h/.cpp | chooseDuration、create、sample、sampleHorizon；保存不可变路径和时间限制 |
| core/tracking/planar_tracker.h/.cpp / HomeFrame | fromState→原点+初始yaw；toWorld/toHome做固定坐标转换 |
| 同上 / PlanarTracker | validateConfig→Status；setConfig更新已校验参数但保留任务；setGoal校验后进入BRAKING；planFrom生成线段/轨迹；update(state,dt)推进阶段并输出物理请求；reset清任务计时/轨迹 |
| core/tracking/hippo_allocator.h/.cpp | 构造保存B/B逆；forceFromThrottle/throttleFromForce对应单桨曲线；allocate(Fx,M)→AllocationOutput，无上一周期状态 |
| ros/state_adapter.h/.cpp | convert检查frame/时间/有限值/单位四元数、旋转速度；保存上一有效时间戳；reset清历史 |
| ros/point_tracking_node.h/.cpp | 创建算法对象；onOdometry丢弃坏帧/更新有效状态、首次建home；onGoal检查并启动任务；onTimer检查→update→allocate→sendMotors |
| ros/point_tracking_parameters.cpp | loadConfig读取启动参数；readParameterValues更新候选副本；validateParameters检查候选；onParameters只校验，applyParameters在ROS提交后更新tracker/allocator；logConfig打印生效值 |
| 同上 | checkGraph检查唯一电机发布者和无setpoint源；checkState检查时序/运动/空间；sendMotors边界复查后发布 |
| 同上 | stopOutput立即归零+有限补发；onStop取消任务；onReset等待归零后清故障/状态，保留home；prepareShutdown正常退出共用归零路径 |
| 同上 | publishHome发Pose和静态TF；publishDisplay降频发布参考/路径；publishDiagnostics发布状态/误差/控制/时序，阶段变化写终端 |
| ros/tracking_main.cpp | init→单线程executor→正常信号置标志→prepareShutdown→有界spin→shutdown |
| bringup/config/point_tracking.yaml | 增益、任务容差、空间/时效阈值、执行器限幅；ROS参数服务可更新，保存文件本身不触发更新 |
| bringup/launch/hippo_point_tracking.launch | 世界+原版Hippo无mixer+point_tracking.launch；用户日常总入口 |
| bringup/launch/point_tracking.launch | 自研节点+可选RViz，只可接无mixer的Hippo实例 |
| bringup/rviz/point_tracking.rviz | 实际里程计、计划/实际路径、参考/目标，Fixed Frame=map |

### 6.1 参数和检查的职责（2026-10-06）

参考本地USTROV的`actuator_mixer_node_params.cpp`和`geometric_control_node_params.cpp`：模块使用配置限幅，控制增益可由参数回调更新。未修改上游，也没有移植PX4固件。

- 参数入口：数组维度、有限值、正/非负范围、活动盒上下界与参数关系检查一次。删除0.2m/s、3N、0.1N·m及状态/深度参数共同≤1等试验上限。允许零增益关闭相应项。Status持有字符串，错误带参数名、数值和要求。
- ROS参数事务：onParameters在config/limits副本上验证，无副作用；ROS提交后applyParameters更新实际对象。无新线程，无定时读YAML。增益、力/力矩及电机限幅下周期生效；已生成的五次轨迹保持原时间律，速度/加速度在下一段planFrom生效。home和任务进度不重置。
- 实际运动监测：max_actual_speed_mps、max_tilt_rad、max_angular_speed_radps、max_depth_drift_m为0时关闭该项。启用实际速度检查时其阈值必须大于参考上限；时效参数必须为正。坐标接口为read_only，仿真期间use_sim_time保持true。
- 消息入口：StateAdapter保留坐标、时间单调性、有限值和四元数检查。节点丢弃单帧错误，不刷新健康时间；超时、时间回退、多电机发布源仍停止归零。C1还保留全零基线确认、单通道和有限脉冲流程，这些属于试验本身的要求。
- 算法：保留零路径、数值溢出、四元数、采样区间等数学检查以及制动/转向阶段条件。contains不再每周期重验边界配置；samplePulse不再每周期重验固定ProbeConfig。core的dt仅检查有限且>0，ROS配置max_ros_step_s负责调度容差。
- 执行器：HippoAllocator维护由max_thruster_command算出的单桨最大推力，饱和同比缩放；sendMotors仅校验归一化接口。1是接口最大幅值，0.4是可改的默认值。归零、状态超时及下层看门狗不因本次整理取消。
- C1/预览：删除额外写死的试验范围和订阅者/节点名门槛；配置仍在启动时固定，当前在线调参仅对到点节点开放。预览显示点数的资源上限、ROS时间戳可表示范围仍保留。

回归验证覆盖高于旧门槛的配置、事务回滚、热改限幅、当前轨迹连续性、单帧错误/持续丢失、真实多源冲突及停止归零；Gazebo结果和具体命令统一记入README，不将接口假状态测试当成动力学验证。
| core/test/test_planar_tracking.cpp | 坐标、独立力矩平衡、曲线逆映射/限幅、身后目标、换目标、保持、LOS与时间边界 |
| ros/test/test_point_tracking.cpp | 人工状态/clock+假bridge；目标、无任务无输出、stop、暂停锁存、复位不重启、多源冲突 |

core/ros均为现有包内新增文件；CMake安装节点并登记正式测试，ROS包新增tf2_ros依赖。没有新增空包或将每个算法类拆成ROS节点。

## 7. 扩展与真机迁移

- NMPC（2026-11-10用户明确）：保留home、状态适配、路径/轨迹、执行分配和运行检查；联合输出Fx/Mx/My/Mz，替换现有跟踪力及三轴姿态PD，保留PD为独立对照。直接设计非线性预测、代价/约束、NLP求解与结果验收，不实施原线性QP/OSQP前置方案。首任务和模型草案见§7.1；具体文件/函数设计确认后再实现。
- 多航点：目前逐个发布目标，运动中可替换；连续曲线/非零端速的多段拼接尚未实现。
- 真机：另做状态与执行器适配，核验FLU/FRD、ENU/NED、速度所属坐标、深度符号、时间、有效性、实际分配矩阵与推力标定、Pi周期及PX4权限/看门狗。命名空间只能隔离话题名，不能完成这些迁移。
- home：真实上电时刻若要跨控制节点重启保留，需要由独立定位/任务管理层建立并保存，当前原点属于单次节点生命周期。
- 视觉：实机下视AprilTag定位结果经标定、融合、时效/失效检查后进入状态适配；不将图像直接塞入当前跟踪器。

### 7.1 首个联合NMPC任务与模型草案（2026-11-10，仅设计）

用户已明确直接采用NMPC。本节给出完整任务的设计建议；第1批模型/积分已在11-16依据§7.3确认并实现，优化及闭环接入批次仍在相应讲解后提交函数级设计。代价初稿与逐项起始尺度见MPC_LEARNING_ROADMAP§0.12，逐段动力学等式见§0.13。工程参考及源码阅读边界见根目录LITERATURE§0.7；学习进度仅维护MPC_LEARNING_ROADMAP。

**任务：原Hippo小幅水平斜向到点，同时恢复并保持姿态。**

| 项目 | 首轮设计值/含义 |
|---|---|
| 反馈与被控体 | 原Hippo Gazebo，真值Odometry；无外加水流，既有物理分配/推进器插件 |
| 初始状态 | 世界位置(2,2,-0.5)m；yaw=0，roll=+5°、pitch=-5°；三轴线速度与角速度为零。home取初始位置及水平yaw，之后固定 |
| 水平参考 | home内从(0,0)到(0.40,0.15)m，12s五次时间律，再观察3s；路径约0.427m、参考峰值速度约0.067m/s。复用LinePath/QuinticTrajectory，不照搬当前高速YAML |
| 姿态参考 | roll/pitch回零，yaw朝向目标方向约20.6°；由同一个NMPC协调四输入，不先用PD完成转头再声称NMPC完成整个任务 |
| 深度 | 状态预测与日志保留z/vz，但不罚到固定深度；首轮选择完全浸没工况。z_W达到-0.15m或离开试验范围即停止并记录模型适用边界，不让求解器穿过水面切换 |
| 初始预测配置 | 控制/预测间隔0.05s，30段，预测1.5s；这是待测起点，未证明20Hz实时率，依耗时/误差再调 |
| 推进器约束 | 沿用max_thruster_command=0.4时的曲线，单桨推力幅值约2.6396N；NMPC内部约束G逆乘u的每个分量，G为当前4×4分配矩阵。原PD逐轴力矩裁剪不是联合可行域 |
| 初始验收目标 | 最后2s水平位置误差≤0.025m、水平速度≤0.015m/s；roll/pitch及目标yaw误差各≤3°；有效输出均满足推进器约束/有限值/时效检查。误差阈值为本项目拟定目标，不是已取得结果 |
| 单项变化 | 第二组试验只将被控体前向线性阻尼5.39增至7.007 N·s/m（+30%），控制器名义参数不变；比较完整误差、输入、求解耗时/失败及深度漂移，不预写改善结论 |

评分采用窗口内逐节点参考，末节点使用同一时间的状态跟踪项，首版倍率候选为1。第8轮结合数值闭环冻结配置并给出运行命令。首组试验还需检查设定姿态/位置的仿真入口，不能把上表当已在当前launch生效。10轮主线及模型/核心/ROS三个实现批次统一维护于该路线文件。

**状态与输入。** 采用13个存储分量：p_W三维世界位置[m]、q_WB四维单位四元数[无量纲]、v_B三维机体线速度[m/s]、omega_B三维机体角速度[rad/s]。W为z向上的map，B为FLU；四元数表示B到W旋转，数值打包顺序计划明确为w/x/y/z，ROS消息边界按字段转换。四元数只有3个独立自由度，13个数不代表13个独立运动自由度。反馈来自RobotState，v_W转回v_B；预测节点是优化变量，首节点固定为本周期反馈，不能与测量混称。

输入保留u=[Fx,Mx,My,Mz]，前向力[N]和三轴力矩[N·m]，全部在B；推进器推力f=G逆乘u，在优化中满足单桨边界。优化选择整段u，验证通过后仅把第一步交HippoAllocator。日志同时保存请求u、单桨f、油门、分配后估计wrench以及可获得的仿真推力反馈；分配后估计不是实测。

**连续/离散预测。** 保留完整非线性位姿运动学、刚体速度耦合、水动力插件的附加质量相关速度耦合、线性阻尼、重力/浮力与浮心恢复力矩。完全浸没时采用插件的恒定浮力；不把水面分段函数隐去后用于过水面任务。参数从本地URDF/SDF/插件核对：基体质量2.31kg，惯量(.0024,.010717,.010717)kg·m²；平移阻尼(5.39,17.36,17.36)N·s/m，转动阻尼(.00174,.007,.007)N·m·s/rad；浮力补偿1.01、浮心偏置(0,0,.01)m。附属link的小惯量在运行SDF和开环预测检验中处理。插件added_mass_linear=(1.11,2.8,2.8)、added_mass_angular=(.00451,.0163,.0163)进入速度耦合项，不能未经核验又加入加速度惯量。

计划用RK4数值积分并将四元数规范化纳入离散映射/导数；零范数初值拒收，不额外叠加冗余的每节点单位范数等式。当前推进器上/下行时间常数为0，可先用已核验静态推力映射而不增广电机状态；以后引入滞后时需同步增广模型。这里的13状态是首版选择，不是四输入决定的上限。

**优化与工具。** 采用直接多重打靶：每个预测节点的状态和每段输入均进入优化，非线性积分关系作为等式约束。首版建议CasADi C++建立表达式/自动求导，IPOPT求解非线性规划；Eigen处理数值几何和现有接口。参考JunWeiaa工程的分层、四元数状态和执行器约束，不复制NED/FRD八推进器模型。acados支持C部署，但参考工程依赖MATLAB/Python生成；遵守当前全C++约定，不自动加入该生成链。若实测性能需要，再比较acados C接口及生成路径，保留同一模型/问题/日志接口。

**复用和验证。** 复用StateAdapter、RobotState、HomeFrame、LinePath、QuinticTrajectory::sampleHorizon、HippoAllocator及仿真桥。新NMPC输出替代PlanarTracker里的PD/LOS控制决策；原BRAKING/TURNING/参考暂停逻辑不会自动照搬，任务管理与失败处理在函数设计时明确。模型先做零输入漂移、四输入单独脉冲及组合输入的预测—Gazebo短时对照，再做名义/阻尼变化闭环；求解器需记录状态、原始约束残差、最优性指标、耗时、初值和解年龄。到期/失败不发布未验收结果；仿真终止行为与回退在实现前冻结。没有运行结果，本轮未改代码、上游或安装依赖。

### 7.2 第2轮：Hippo连续非线性模型（2026-11-11，设计与推导）

本节将§7.1的模型范围展开成可检查的连续方程；2026-11-16已按§7.3实现数值模型与预测器。教学读法、算例任务及掌握进度统一在MPC_LEARNING_ROADMAP§0.5–0.7，实际运行结果见README§15。这里预测的是Hippo仿真，数值不是当前四推进器真机的标定结果。

#### 7.2.1 坐标、状态和模型接口

W为z向上的固定世界系，B为随Hippo旋转的FLU机体系（x前、y左、z上）。本轮推导以URDF基体质心与B原点重合、B轴为惯量主轴的基体近似为前提；附属link造成的总质量、惯量和质心偏移在NMPC-A对运行SDF核对后处理，不直接将基体近似称为整机精确模型。

记t为连续时间，单位s，点号表示对t求导。此处不使用预测步或求解器迭代编号；当前反馈和未来预测状态都可代入同一个方程。

\[
x=\begin{bmatrix}p_W\\q_{WB}\\v_B\\\omega_B\end{bmatrix}\in\mathbb R^{13},
\qquad
u=\begin{bmatrix}F_x\\M_x\\M_y\\M_z\end{bmatrix}\in\mathbb R^4.
\]

方括号表示按行竖直拼接；\(\mathbb R^n\)表示由n个实数组成的列向量。状态x由四块构成：

| 符号 | 维数、物理意义与单位 | 数据角色 |
|---|---|---|
| \(p_W=(p_{W,x},p_{W,y},p_{W,z})^T\) | 3×1，B原点在W的位置，m | 首节点来自反馈；未来节点是受动力学约束的预测状态 |
| \(q_{WB}=(q_0,q_1,q_2,q_3)^T\) | 4×1，B到W的单位四元数，无量纲；顺序w/x/y/z | 同上；\(q_0\)为标量部，后三项为向量部 |
| \(v_B=(v_x,v_y,v_z)^T\) | 3×1，原点线速度在B中的分量，m/s | 同上；本节短写的x/y/z下标均指B轴 |
| \(\omega_B=(\omega_x,\omega_y,\omega_z)^T\) | 3×1，机体角速度在B中的分量，rad/s | 同上；不是一般姿态下的roll/pitch/yaw角导数 |
| \(u\) | 4×1，可选前向力\(F_x\)[N]与三个轴力矩\(M_x,M_y,M_z\)[N·m]，均在B | 优化器尝试的输入；传给模型时是一次给定的候选值 |

上标T表示转置，将横排数字变为列向量。四元数满足\(q_0^2+q_1^2+q_2^2+q_3^2=1\)，因此13个存储量只有12个独立状态自由度（位姿6＋速度6）。这是空间六自由度运动的状态表示，不是13个空间运动方向。四个输入限制直接可施加的力/矩，不限制预测状态只能有八个数。

连续模型接口用数学形式写为\(\dot x=f_c(x,u;\vartheta)\)：\(f_c\)表示计算变化率的函数，输出13×1；分号后的\(\vartheta\)是本节参数表的集合，在名义模型中固定，不是控制决策变量。输出四块单位依次为m/s、1/s、m/s²、rad/s²，不能给整个状态向量强加同一个单位。

#### 7.2.2 位置和姿态怎样变化

\(R_{WB}=R(q_{WB})\)为由单位四元数算出的3×3无量纲旋转矩阵，将B中向量转换到W；下标WB表示“从B到W”。它随姿态变，不是固定参数：

\[
R_{WB}=\begin{bmatrix}
1-2(q_2^2+q_3^2)&2(q_1q_2-q_0q_3)&2(q_1q_3+q_0q_2)\\
2(q_1q_2+q_0q_3)&1-2(q_1^2+q_3^2)&2(q_2q_3-q_0q_1)\\
2(q_1q_3-q_0q_2)&2(q_2q_3+q_0q_1)&1-2(q_1^2+q_2^2)
\end{bmatrix}.
\]

世界位置变化率就是世界速度，所以

\[
\boxed{\dot p_W=R_{WB}v_B.}
\]

维数为(3×3)(3×1)=3×1。反向转换用\(R_{WB}^T\)，旋转矩阵的转置等于其逆；现有RobotState保存\(v_W\)[3×1，世界线速度，m/s]，模型入口应计算\(v_B=R_{WB}^Tv_W\)。

为看懂这一乘法，暂取水平姿态，仅有航向角\(\psi\)[标量，绕世界+Z按右手规则旋转的角，rad]，则

\[
\begin{bmatrix}\dot p_{W,x}\\\dot p_{W,y}\end{bmatrix}
=\begin{bmatrix}\cos\psi&-\sin\psi\\\sin\psi&\cos\psi\end{bmatrix}
\begin{bmatrix}v_x\\v_y\end{bmatrix}.
\]

这里是(2×2)(2×1)；sin/cos作用于角度。\(v_x=0.10\)m/s、\(v_y=0\)、\(\psi=30°=\pi/6\)rad时，世界速度为(0.08660,0.05000)m/s。改变朝向，就改变同一机体前向运动在世界中的方向。这个平面截面只用于解释完整三维模型，不另建平面控制器。

采用Hamilton四元数约定，B中角速度给出下面四个姿态分量的变化率：

\[
\begin{aligned}
\dot q_0&=-\tfrac12(q_1\omega_x+q_2\omega_y+q_3\omega_z),\\
\dot q_1&=\tfrac12(q_0\omega_x+q_2\omega_z-q_3\omega_y),\\
\dot q_2&=\tfrac12(q_0\omega_y+q_3\omega_x-q_1\omega_z),\\
\dot q_3&=\tfrac12(q_0\omega_z+q_1\omega_y-q_2\omega_x).
\end{aligned}
\]

单位为1/s，角速度按rad/s输入。这里的1/2来自单位四元数用半角表示旋转，不是QP目标函数的系数约定。以纯偏航为例，\(q_0=\cos(\psi/2)\)、\(q_3=\sin(\psi/2)\)、\(q_1=q_2=0\)，对时间求导便出现1/2。实际积分与范数修正在第3轮讲解。

#### 7.2.3 先列出作用在机体上的力与力矩

以下每个F是3×1力向量[N]，每个\(\tau\)是3×1力矩向量[N·m]，全部在B表达；它们由状态、候选输入和固定参数计算，不是额外优化变量。下标prop表示推进器合成，h表示水动力，gb表示重力与浮力之和，b表示浮力。

\[
F_{\mathrm{prop},B}=(F_x,0,0)^T,
\qquad \tau_{\mathrm{prop},B}=(M_x,M_y,M_z)^T.
\]

这明确表达当前Hippo没有独立的机体侧向/垂向推进力。\(M_x\)等是输入力矩，不与下文质量m或惯量混用。

定义三个平移阻尼系数\(d_x,d_y,d_z\)[N·s/m]和三个转动阻尼系数\(d_{\omega x},d_{\omega y},d_{\omega z}\)[N·m·s/rad]；均为固定非负参数。另定义\(A_v=\operatorname{diag}(a_x,a_y,a_z)\)[3×3，kg]及\(A_\omega=\operatorname{diag}(b_x,b_y,b_z)\)[3×3，kg·m²]，分别存本地插件的added_mass_linear/angular。diag表示只在主对角线上放这三个数，其余元素为零，例如\(A_vv_B=(a_xv_x,a_yv_y,a_zv_z)^T\)。

叉号×是三维向量叉乘，不是逐元素乘法：对任意列向量\(a=(a_1,a_2,a_3)^T\)、\(b=(b_1,b_2,b_3)^T\)，其定义是

\[
a\times b=(a_2b_3-a_3b_2,\ a_3b_1-a_1b_3,\ a_1b_2-a_2b_1)^T.
\]

本地插件逐项对应为

\[
F_{\mathrm h,B}=
-\begin{bmatrix}d_xv_x\\d_yv_y\\d_zv_z\end{bmatrix}
-(A_vv_B)\times\omega_B,
\]
\[
\tau_{\mathrm h,B}=
-\begin{bmatrix}d_{\omega x}\omega_x\\d_{\omega y}\omega_y\\d_{\omega z}\omega_z\end{bmatrix}
-(A_vv_B)\times v_B
-(A_\omega\omega_B)\times\omega_B.
\]

例如力的第一分量为\(-d_xv_x+a_zv_z\omega_y-a_yv_y\omega_z\)，力矩的第三分量为\(-d_{\omega z}\omega_z+(a_y-a_x)v_xv_y+(b_y-b_x)\omega_x\omega_y\)。这两个展开式可用于检查叉乘顺序及源码正负号；不能因统称“科氏力”就凭印象改变符号。

令\(m\)[kg]为本基体模型的刚体质量，\(g_0=9.81\)m/s²为重力加速度大小，\(\beta_0\)[N]为完全浸没时浮力大小，\(r_{b,B}\)[3×1，m]为B原点到浮心的向量。当前基体近似取\(\beta_0=1.01mg_0\)、\(r_{b,B}=(0,0,0.01)^T\)m，则

\[
F_{\mathrm{gb},B}=R_{WB}^T\begin{bmatrix}0\\0\\\beta_0-mg_0\end{bmatrix},
\qquad
\tau_{\mathrm b,B}=r_{b,B}\times
\left(R_{WB}^T\begin{bmatrix}0\\0\\\beta_0\end{bmatrix}\right).
\]

重力向世界−Z，浮力向世界+Z，先在W写出再旋转到B。质心在B原点时，重力关于该点的力矩为零；浮心偏置使浮力产生力矩。模型总力/矩定义为

\[
F_{\mathrm{tot},B}=F_{\mathrm{prop},B}+F_{\mathrm h,B}+F_{\mathrm{gb},B},
\quad
\tau_{\mathrm{tot},B}=\tau_{\mathrm{prop},B}+\tau_{\mathrm h,B}+\tau_{\mathrm b,B}.
\]

当前插件完全浸没条件取决于浮心世界高度，而不只看B原点：\(p_{W,z}+(R_{WB}r_{b,B})_z\le-0.10\)m时浮力比例为1；括号下标z表示取第三分量。本首任务工作域保持在此条件内。水面过渡、接触、外加水流不在这个名义模型中。

#### 7.2.4 为什么机体系的速度导数不只是力除以质量

若速度在固定世界系表达，牛顿第二定律为\(m\dot v_W=F_{\mathrm{tot},W}\)，其中\(F_{\mathrm{tot},W}=R_{WB}F_{\mathrm{tot},B}\)。但\(v_W=R_{WB}v_B\)的旋转矩阵随时间变化，求导要保留两项：

\[
\dot v_W=\dot R_{WB}v_B+R_{WB}\dot v_B
=R_{WB}(\omega_B\times v_B+\dot v_B).
\]

其中\(\dot R_{WB}\)是旋转矩阵对时间的导数；\(\dot R_{WB}v_B=R_{WB}(\omega_B\times v_B)\)表示机体坐标轴旋转造成的分量变化。左乘\(R_{WB}^T\)，代入力平衡，再将叉乘项移到右边，得到

\[
\boxed{\dot v_B=F_{\mathrm{tot},B}/m-\omega_B\times v_B.}
\]

这里除m是三个分量分别除以同一个质量，输出3×1的m/s²。举例：瞬时\(v_B=(0.1,0,0)^T\)m/s、\(\omega_B=(0,0,0.2)^T\)rad/s时，\(-\omega_B\times v_B=(0,-0.02,0)^T\)m/s²。它解释坐标轴左转时同一运动矢量在机体系看起来向右，不等于新增一个侧向推进器。

令\(I_B=\operatorname{diag}(I_x,I_y,I_z)\)[3×3，kg·m²]为基体关于质心的转动惯量，三个对角量为固定正参数。\(I_B\omega_B\)是B中角动量[3×1，kg·m²/s]。对它做同样的旋转坐标求导，角动量定律为

\[
I_B\dot\omega_B+\omega_B\times(I_B\omega_B)=\tau_{\mathrm{tot},B}.
\]

将叉乘项移到右边并乘惯量逆矩阵，得到

\[
\boxed{\dot\omega_B=I_B^{-1}
\left[\tau_{\mathrm{tot},B}-\omega_B\times(I_B\omega_B)\right].}
\]

上标−1表示矩阵求逆；对本对角惯量，计算等价于各分量分别除以\(I_x,I_y,I_z\)，不是要求实现时每次调用通用求逆。输出为3×1的rad/s²。位置、姿态、线速度、角速度四组方程合计3＋4＋3＋3=13个变化率，即完整的\(f_c\)。

非线性来自旋转与速度的乘积、四元数与角速度的乘积以及各速度分量的乘积。阻尼本身取线性模型，不会使完整系统变成线性系统。这里保留原非线性关系，没有建立线性MPC。

#### 7.2.5 参数和已有源码的对应

表中源码路径相对于外部`USTROV/ustrov_ws/src/`；除专门说明，数值为本地URDF基体参数，不是运行整机辨识值。

| 参数 | 当前数值/单位 | 已核读来源与使用位置 |
|---|---|---|
| \(m\) | 2.31kg | `ustrov_sim/models/hippo3/urdf/hippo3_params.xacro`的base_mass；`hippo3.xacro`基体惯性原点默认零 |
| \((I_x,I_y,I_z)\) | (0.0024,0.010717,0.010717)kg·m² | 同参数文件；基体无惯性积 |
| \((d_x,d_y,d_z)\) | (5.39,17.36,17.36)N·s/m | 同参数文件；`hydrodynamics.cpp::ParseHydrodynamics`将其以负号填入阻尼矩阵 |
| \((d_{\omega x},d_{\omega y},d_{\omega z})\) | (0.00174,0.007,0.007)N·m·s/rad | 同上；乘B中角速度得到阻尼矩 |
| \((a_x,a_y,a_z)\) | (1.11,2.8,2.8)kg | added_mass_linear；`UpdateForcesAndMoments`的corriolis_force_matrix |
| \((b_x,b_y,b_z)\) | (0.00451,0.0163,0.0163)kg·m² | added_mass_angular；同函数corriolis_torque_matrix |
| 浮力补偿、浮心 | 1.01；(0,0,0.01)m | `hippo3.xacro`；`buoyancy/buoyancy_private.cpp::ApplyBuoyancy`使用运行link质量乘9.81与补偿系数，旋转浮心偏置后计算叉乘力矩 |
| 推进器合成输入 | [Fx,Mx,My,Mz]；N/N·m | 自研`rov_control_core/src/tracking/hippo_allocator.cpp`的G与allocate；本节输入按可实现的合成力/矩解释，联合限制在第5轮构造 |

当前水动力插件把added_mass参数用于速度乘积力/矩，已读函数中没有将附加质量乘加速度的项。因此本模型不直接把\(A_v\)加到质量、把\(A_\omega\)加到刚体惯量。常规海洋航行器模型包含附加惯量及其匹配耦合，理论结构见[Fossen作者说明](https://www.fossen.biz/html/marineCraftModel.html)；本节按本地插件计算方式建立仿真预测器，二者不能未经核验混合。

参数用于仿真时须核对实际生成/加载的SDF（本批核对结果见README§15.5）：固定连接保留或合并、附属link、启用传感器附件及其惯性会影响总质量/惯量/质心；浮力插件使用的link质量也须保持独立来源。若B原点不再与合成质心重合，须引入质心偏置项或明确做坐标转换，不能只换一个m数值。第3轮的短时开环对照负责检验这份推导与实际仿真的差异。

#### 7.2.6 恢复力矩的手算检查

使用基体参数得到\(\beta_0=1.01\times2.31\times9.81=22.887711\)N，净向上力为0.226611N。取只有滚转角\(\phi=+5°\)[绕B的x轴按右手规则，标量姿态角]、俯仰/偏航为零、角速度为零，则浮力在B为\((0,\beta_0\sin\phi,\beta_0\cos\phi)^T\)。用\(r_{b,B}=(0,0,0.01)^T\)m叉乘该力，得到滚转分量

\[
\tau_{\mathrm b,B,x}=-0.01\beta_0\sin\phi\approx-0.01995\ \mathrm{N\cdot m}.
\]

正滚转偏离会受到负滚转力矩；这说明浮心高于质心带来恢复趋势。改变浮心高度会改这个力矩，而非只改向上的净浮力。该瞬时符号检查不是闭环稳定性证明。

#### 7.2.7 一个完整的瞬时模型算例

沿用上表基体参数，取世界位置\(p_W=(2,2,-0.5)^T\)m；水平且yaw=30°，因此\(q_{WB}=(0.9659258263,0,0,0.2588190451)^T\)；\(v_B=(0.10,0,0)^T\)m/s、\(\omega_B=(0,0,0.20)^T\)rad/s。候选输入为\(u=(0.60,0,0,0.002)^T\)，第一项N，其余N·m。该快照服务于手算，不改变§7.1闭环初值。

按上述公式逐步代入：

1. 浮心世界高度为−0.49m，处于完全浸没区；浮力矩为零，净重浮力为(0,0,0.226611)N。
2. 平移阻尼为(−0.539,0,0)N；added_mass相关耦合力为(0,1.11×0.10×0.20,0)=(0,0.0222,0)N。
3. 总力为(0.061,0.0222,0.226611)N，除质量后还需减\(\omega_B\times v_B=(0,0.020,0)^T\)m/s²。
4. 偏航阻尼力矩为−0.007×0.20=−0.0014N·m，其余水动力力矩和刚体转动耦合为零；净偏航力矩0.0006N·m，除\(I_z\)得到角加速度。
5. 由旋转矩阵计算世界位置变化率，由四元数方程计算姿态变化率。

| 输出块 | 结果（按分量顺序） | 单位 |
|---|---|---|
| \(\dot p_W\) | (0.08660254,0.05000000,0) | m/s |
| \(\dot q_{WB}\) | (−0.02588190,0,0,0.09659258) | 1/s |
| \(\dot v_B\) | (0.02640693,−0.01038961,0.09810000) | m/s² |
| \(\dot\omega_B\) | (0,0,0.05598582) | rad/s² |

负的\(\dot v_y\)是机体系分量变化，不能单独解释成世界系向右加速度：应先加回坐标旋转项再旋转到W。这些值来自独立方程代入；本批已作为连续模型测试的预期值逐项通过，并完成解析/步长收敛检查。Gazebo对照使用另行记录的实际初态与输入，结果见README§15.5。

### 7.3 第1批：模型与积分预测的函数级设计（2026-11-16，已确认并实现）

这是第3/10轮的已确认设计，用户明确批准后已连续完成下列C++组件、配置示例与正式测试。连续公式来源为§7.2，RK4推导、算例和时间编号见MPC_LEARNING_ROADMAP§0.7；构建、数据流读法、实测数值与Gazebo对照集中在README§15。优化器选择输入的功能在第7轮接入。

**命名答疑（2026-11-16）。** 本批即“第1批代码：模型与积分”，NMPC-A仅为原批次简称。`HippoDynamics`与当前Hippo有直接关系：四输入方向、水动力插件的速度耦合形式、完全浸没浮力和浮心模型均按该仿真实现选取，不是只换任意AUV参数就能通用。因此具体动力学、参数类型和分配器保留Hippo名。状态打包和RK4算法本身可复用；按用户偏好，通用13维状态存储类型改名`AuvCtrlStateVector`，`packState`与`Rk4Predictor`保持描述功能的名称。现阶段积分器接口仍接本批Hippo模型；以后换动力学需要显式适配，不能仅改名字就称已通用化。实现已采用这些名称，未改动既有分配器。

#### 7.3.1 范围、复用和完整数据流

复用`rov_control_core`的C++17/Eigen、`RobotState`、`Status/Result<T>`与`HippoAllocator`；已有独立CMake/CTest和ament构建继续使用。核心不依赖ROS。HomeFrame、轨迹采样、PlanarTracker、PointTrackingNode及执行器发布链本批不改；预测器接口不主动调用PD、求解器或分配器。`HippoAllocator`仅由独立示例调用，用于展示请求与分配估计输入的差异。

```text
YAML模型参数/积分设置/初始状态/分段候选输入
  → loadConfig → create：校验一次固定参数，保存不可变参数
  → packState：RobotState(v_W) → 13维状态(v_B)，显式wxyz打包
  → expandInputSegments：每个预测区间一组四输入
  → 示例调用HippoAllocator：请求u → 单桨f/油门/静态估计u_alloc
  → rollout(x0, u_alloc序列)
       → step(x_i, u_i)
          → L次rk4Substep
             → 4次evaluate：更新力/矩、变化率
             → 规范化四元数、检查数值/模型适用域
       → 保存N+1个状态与N段诊断
  → writeCsv + writeManifest：预测结果、请求/分配估计、实际配置
```

其中u_alloc是分配器`achieved`的静态估计，不是传感器实测。以后NMPC内的预测直接使用优化变量u，靠联合约束保证可分配；不能在`evaluate`或`step`内部偷偷限幅。进入真实控制周期时，只把首个验收合格输入交执行层，属于第9轮职责。

#### 7.3.2 数据结构与固定决定

| 类型/数据 | 字段、单位与责任 |
|---|---|
| `AuvCtrlStateVector` | `Eigen::Matrix<double,13,1>`；零起始索引0–2为p_W[m]，3–6为q_WB的w/x/y/z，7–9为v_B[m/s]，10–12为omega_B[rad/s]。统一命名索引常量，代码不散落裸索引 |
| `ControlInput` | `force_x_N`标量、`torque_B_Nm`三维向量；转换到既有四维分配接口时显式拼接 |
| `HippoModelParams` | `mass_kg`、3×3对称正定`inertia_B_kgm2`、三维线性/转动阻尼、三维added_mass_linear/angular、`gravity_mps2`、独立`buoyancy_force_N`、`buoyancy_center_B_m`、完全浸没浮心高度上界`full_submergence_z_W_m`。首配置来自§7.2基体近似；浮力与刚体质量分开保存，以便匹配插件实际使用的link质量 |
| `ModelEvaluation` | 13维`dx_dt`；机体系推进、水动力、重浮力的分项力/矩，以及合力/合矩；浮心高度余量[m]。每次调用产生，不保留历史、不自行写日志 |
| `QuaternionSettings` | 定义在模型头文件；边界输入四元数范数容差`norm_tolerance=1e-3`、非零范数下界`min_norm=1e-12`，模型创建时检查并保存；状态打包与积分器共用同一设置 |
| `IntegrationSettings` | `sample_period_s=0.05`、`substeps=4`；积分器构造时检查；都是实验设置，积分器的四元数规则从模型读取 |
| `PredictionStep` | 本步终态、各内部阶段最小浸没余量、规范化前最大四元数范数偏差；不含真实反馈时间 |
| `PredictionResult` | N+1个状态（含初值）和N个`PredictionStep`诊断。N由输入序列长度确定；时间为i×sample_period_s相对起点，不读取墙钟 |
| 示例专用`DemoConfig/RequestedSegment` | 全部模型参数、初始`RobotState`、积分设置、分配指令上限、每段整数步数与四输入。固定配置从YAML读入，预测序列由段落展开 |

模型和积分器只保存不可变参数、已验证的惯量分解/逆矩阵和积分设置；没有上一控制输入、热启动缓存或ROS时钟。预测返回值独立于对象，失败不得覆盖调用方上一次有效结果。以后输入变化率所需的上一执行输入属于控制器状态，不塞进动力学对象。

**四元数数值规则。** 外部初态先检查有限值、非零范数和接近单位长度，再只修正容差内的误差。RK4内部临时四元数一般不严格单位：计算旋转矩阵时使用临时四元数的单位化副本；四元数微分公式仍使用原临时分量。每个完整RK4子步结束后，再规范化其四元数块。这样明确了单位球面外的数值延拓，后续CasADi须采用相同规则并对规范化求导。禁止每步强制w为正造成符号跳变；q与−q按同一旋转验收。过小范数返回失败。

**模型适用域。** 物理解释限定完全浸没、B原点与质心重合、无外加水流/接触。`evaluate`可在数学上计算恒浮力公式的延拓，同时返回浸没余量；`step/rollout`用于生成可解释的物理预测，会检查每个内部阶段及输出，越出适用域返回带区间/子步的错误。未来优化器内部评估允许暂时不可行的点，须使用光滑公式并将适用域另写为约束，不能把这种错误分支塞进符号图。离散阶段检查不作为连续时间全程约束保证。

#### 7.3.3 文件、函数、输入输出和内部状态

下列路径均相对于`ROV_Control/src/rov_control_core/`。新增自研代码按`.h/.cpp`、两空格、独占行大括号、中文公式/单位/边界注释实现。

| 文件 | 已实现函数/类 | 输入→输出、调用关系和状态 |
|---|---|---|
| `include/rov_control_core/prediction/hippo_dynamics.h`、`src/prediction/hippo_dynamics.cpp` | `packState(state, quaternionSettings)` | 已有RobotState＋已验证的四元数检查设置→`Result<AuvCtrlStateVector>`；检查有限值/四元数，v_W旋转回v_B，按wxyz逐项写入。时间戳不放入13状态，由调用者另存；无内部状态 |
| 同上 | `HippoDynamics::create(params, quaternionSettings)` | 物理参数＋数值检查设置→`Result<HippoDynamics>`；质量/重力正值、惯量对称正定、阻尼/added_mass非负、浮力非负、全量有限；范数容差有限、非负且小于1，min_norm为有限正数且小于1−容差。保存参数/设置和惯量数值分解；原点与质心重合是配置来源的前提，不能从参数正值推出 |
| 同上 | `HippoDynamics::evaluate(x, input)` | 13状态＋给定四输入→`Result<ModelEvaluation>`；按§7.2顺序显式算旋转、分项力/矩、四组变化率。允许RK4内部非单位但非零四元数；检查数值，不做输入裁剪/写日志/访问ROS。由step的4个阶段调用，也供独立模型测试调用 |
| 同上 | `HippoDynamics::params()`、`quaternionSettings()` | 返回已验证物理参数/四元数设置的只读引用，供输出配置、packState和积分检查；不允许运行中绕过校验修改 |
| `include/rov_control_core/prediction/rk4_predictor.h`、`src/prediction/rk4_predictor.cpp` | `Rk4Predictor::create(model, settings)` | 模型＋积分设置→`Result<Rk4Predictor>`；检查周期有限且正、子步数正且可表示、除后内部步长仍有限且正；按值保存只读模型与设置，无反馈历史 |
| 同上 | `step(x, input)` | 一个起点状态＋恒定四输入→`Result<PredictionStep>`；边界初态检查后执行L个子步，同一输入保持整个T_s。任一阶段失败，返回具体子步/原因，不返回“部分成功”的终态 |
| 同上 | 私有`rk4Substep(x, input, h)` | 一个子步初态、恒定输入、内部步长→子步结果及诊断；局部保存s1…s4，调用evaluate四次，再规范化四元数。临时状态是局部变量，不能让第二/第三阶段错误累加 |
| 同上 | `rollout(x0, inputs)` | 初态＋非空四输入数组→`Result<PredictionResult>`；预留N+1个节点，逐段调用step；错误补充预测区间i。返回全段成功结果，失败不伪造后续节点 |
| `examples/hippo_prediction_demo.cpp` | `parseArguments(argc, argv)` | 命令行→配置路径/输出前缀或明确用法错误；仅支持必要参数，无模型计算 |
| 同上 | `loadConfig(path)` | YAML路径→`Result<DemoConfig>`；检查必需字段、数组维数、有限数、整数段步数及计数溢出。按wxyz构造姿态，调用已有分配上限校验；不静默填缺失物理参数 |
| 同上 | `expandInputSegments(segments)` | 分段步数/四输入→逐预测区间输入数组；总长度N，N≥1。无插值和时间重采样 |
| 同上 | `runPrediction(config)` | 配置→带初态、请求序列、分配结果和完整预测的示例结果；调用create/packState/expandInputSegments/allocate/rollout。只在本层调用分配器，确保数学核心可独立使用 |
| 同上 | `writeCsv(result, samplePeriod, path)` | 完整结果、预测区间时长[s]→CSV或I/O失败；终节点无后继输入，输入列留空；不将预测列命名actual/measured |
| 同上 | `writeManifest(config, result, path)` | 实际配置和摘要→YAML侧文件；保存参数数值、初态、输入段、Ts/L/N、模型profile、输入来源`allocation_estimate`及模型评估数。不能只保存可能被改动的原配置路径 |
| 同上 | `main(argc, argv)` | 依次解析→加载→运行→写文件；失败打印已有中文Status并非零退出；日志路径由用户指定，已有输出拒绝覆盖；无执行器/ROS输出 |
| `config/hippo_prediction_demo.yaml` | 声明配置，无函数 | 初态采用§7.2.7的水平yaw30°、世界速度(0.0866025404,0.05,0)m/s、角速度(0,0,0.2)rad/s、位置(2,2,−0.5)m；30段恒定请求[0.60N,0,0,0.002N·m]、Ts=0.05s、L=4、分配上限0.4；物理参数显式列全，profile=`hippo_base_approx` |
| `test/test_hippo_dynamics.cpp` | GTest用例，无生产状态 | 独立展开的手算预期值、坐标/单位/符号及参数拒收，见下表 |
| `test/test_hippo_prediction.cpp` | GTest用例，无生产状态 | 解析特例、RK4误差收敛、四元数、序列语义及失败传播，见下表 |
| 现有`CMakeLists.txt`、`package.xml`、`include/rov_control_core/result.h` | 构建/错误码扩展 | 模型/积分源加入原库；测试加入原CTest/GTest；新增可关闭的`ROV_CORE_BUILD_PREDICTION_DEMO`及示例安装。yaml-cpp只链接示例，不让数学库依赖ROS/YAML；已有错误码末尾追加`OUTSIDE_MODEL_DOMAIN`表达预测越出恒浮力域 |

同一`.cpp`中若仅为减少重复而拆出局部检查辅助函数，保持上述输入/输出与异常语义；不增加未讲解的控制功能。配置解析异常在示例边界转为Status，参数错误不靠运行期捕获后静默归零。

#### 7.3.4 日志和验证方法

CSV每行包含`prediction_step`、`prediction_time_s`、p_W/q_WB_wxyz/v_B/omega_B，及该区间的请求四输入、分配估计四输入、单桨推力、scale和积分诊断；全部状态明确标为prediction。输出末节点仅有状态。该CSV暂不含实际反馈；Gazebo对照另保留真实Odometry源时间及原命令记录，不能用预测自我对比称为模型准确。

| 检查 | 独立预期/验收方法 |
|---|---|
| 状态坐标和顺序 | yaw90°、v_W=(0,0.1,0)m/s转换得v_B=(0.1,0,0)m/s；四元数wxyz显式检查，时间戳不污染状态 |
| 完整瞬时变化率 | §7.2.7的四组值以未舍入参数独立代入；逐项比较，数值误差目标1e-10量级，不能用被测函数生成期望值 |
| 浮力恢复与水动力符号 | §7.2.6的+5°滚转恢复矩为负；负速度阻尼反向；非零三轴速度/角速度时逐项核对叉乘，防止只测零耦合 |
| 单步解析特例 | 浮力=重力的直线特例，h=0.05s、L=1：RK4末速度对解析误差<3e-9m/s、位置误差<2e-9m；完整名义模型仍使用1.01浮力 |
| 步长收敛 | 同一解析特例固定预测1s，依次减半内部步长，比较末位置/速度误差；在截断误差主导区应接近四阶规律，不把误差已到机器精度后的比值硬判失败 |
| 四元数 | 去阻尼/恢复、取各向同性惯量及不产生额外力矩的测试条件，给恒定角速度；与解析旋转比较姿态角误差及q范数；q/−q预测相同物理运动，不只检查范数等于1 |
| 序列长度/保持语义 | N段输入产生N+1状态；两段不同力只在区间边界改变；改变L不改变Ts和NTs；记录4LN次evaluate |
| 错误边界 | NaN/Inf、零四元数、明显非单位外部初态、非正质量/非SPD惯量、负阻尼、零周期/子步、空输入、内部溢出/越出浸没域：返回具体错误且无有效全段结果 |
| 分配一致性 | 示例采用分配估计量预测；另构造联合输入饱和的测试，验证scale<1、CSV请求与分配估计不同，模型未额外裁剪；不把该测试称为执行器实测 |
| 旧功能回归 | 运行原规划、轨迹、跟踪/分配数学测试；构建核对原ROS包仍可链接核心库 |

**短时Gazebo对照。** 数学检查后先核本地实际展开/加载SDF的附属link与惯量、基体质量和浮力插件质量来源。保留`hippo_base_approx`配置作为教学特例，若需要另给经核对的整机参数profile并记录来源；不能仅调阻尼掩盖惯量差异。非零质心偏移或活动附件若无法被现有假设表达，明确补充对应设计再改模型。

复用已有Hippo/C1有限输入入口与真值记录，先做零输入0.5s，再做四通道各自短脉冲，比较从同一实际初态出发、使用记录的分配后输入序列的预测；输入按记录实际时间对齐，不用请求值替代发生饱和后的值。观察位置/姿态/速度误差随时间增长、惯量/浮力/力矩符号与分配差异。该阶段以定位模型差异为目标，报告各量误差，不预写通过；组合输入在单通道来源核清后补做。若本轮可用运行环境或实际记录不足，明确保留第3轮这一检查为未完成，而不把数值测试算作Gazebo匹配。

#### 7.3.5 构建、复现和后续接口

2026-11-16已在WSL Ubuntu-24.04完成独立CMake构建、4个CTest入口共48项用例，并通过Jazzy下核心库/现有ROS节点的colcon构建。现成依赖为Eigen、GoogleTest和示例使用的yaml-cpp；本批没有新增求解器依赖。以下命令已实际运行，复跑时使用新的输出前缀：

```bash
# WSL Ubuntu-24.04终端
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

先以L=4运行名义预测，再只将配置中的L改为8并使用另一个输出前缀，比较同一时间节点结果。两者为同一模型的数值精度比较，不是参数鲁棒性或闭环性能试验。示例失败应非零退出并保留原因；已存在的结果不覆盖。

后续第7轮用CasADi C++表达相同连续公式及RK4离散映射。普通Eigen代码不会自动成为CasADi符号图，因此本批保留容易逐项核对的数值参考实现，届时用共享参数/索引、随机有效状态的数值一致性和导数检查防止两份表达漂移；规范化、输入保持和步长必须完全一致。无需在本批提前安装CasADi/IPOPT。求解器/模型/分配及ROS运行层的替换仍按第7/9轮设计推进。

<a id="nmpc-optimization-design"></a>

### 7.4 第2批函数级设计 · 优化与数值闭环（2026-11-30，已确认并实现）

**本批交付目标。** 让普通 C++ 程序从数值被控体读一次反馈，求解一次联合 NMPC，只执行第一步，推进被控体并读回下一次反馈。第1批已经能够对给定输入进行预测。第7轮在它上面补问题构造、IPOPT 调用、验收和闭环运行器。第8轮用同一运行器做单项变化，第9轮再接 ROS/Gazebo。本节为已确认并执行的设计。实测记录、源码索引和复现命令见 README §16。

#### 7.4.1 一个周期怎样走

以任务时间 4.50 s 为例。运行器从被控体取得此刻的13维状态，调用已有 `sampleHorizon()` 取 4.50 至 6.00 s 的31个参考。窗口末端的世界水平参考为 (2.20, 2.075) m。另传上次推进被控体时使用的四分量输入。控制器求30组候选输入、检查整窗，在 4.50 至 4.55 s 只施加第一组经分配得到的输入。到 4.55 s 比较上次预测的第一步与此刻的被控体反馈，再以新反馈开下一窗。

| 运行时机 | 输入 → 工作 → 输出 |
|---|---|
| 启动一次 | 读模型、分配器和任务 YAML，校验配置，创建参考轨迹、两个数值预测器（控制器名义模型、独立被控体实例）。CasADi 用相同名义参数建立可求导的单步映射、代价及约束，创建一个 IPOPT 求解器对象 |
| 每周期开始 | 当前反馈、同时刻起的31个参考、上一执行输入、任务和周期编号 → 填本轮固定数据。首次用零输入计划滚动预测，后续将上次已执行计划的输入左移一格、末值补齐，从本轮反馈重新预测状态初猜 |
| 求解迭代期间 | IPOPT 试不同的31组状态和30组输入；CasADi 表达式在试探值处计算代价、约束和导数。期间被控体和任务时间均不推进 |
| 求解返回至执行 | 为候选记录结束原因与耗时，用 Eigen 独立复算原问题，分配第一步并核对时效；通过后才推进被控体一个采样间隔。失败返回具体周期、项目和分量，数值试验停止 |

运行器的单周期伪代码如下。每个可能失败的调用都将原因交给运行器，失败的周期终止在相应行。

```text
反馈 = 读取当前数值被控体状态()
参考 = 轨迹.sampleHorizon(任务时间, 0.05 s, 31个预分配元素)
结果 = 控制器.compute(反馈, 参考, 上次施加输入, 周期标识)
若结果没有有效请求，记录原因并停试
分配 = 分配器.allocate(结果.第一步前向力, 结果.第一步三轴力矩)
核对分配偏差、本次标识和当前时效模式的截止时间
新反馈 = 被控体预测器.step(反馈, 分配.achieved)
控制器.commitApplied(本次标识, 分配.achieved, 数值被控体已使用)
记录(本次预测第一步, 新反馈, 结果.第一步请求, 分配, 本周期耗时)
```

`compute()` 的输出带有这次预测的下一状态；`被控体预测器.step()` 产生同一时刻的数值反馈。下一周期采用后者。只改被控体阻尼时，这两个状态的差异正是第8轮要观察的量。

#### 7.4.2 传给函数的三组数据

| 所有者 | 数据与约定 |
|---|---|
| 初始化配置 | 复用 `HippoModelParams`、`QuaternionSettings`、`IntegrationSettings` 及 `HippoAllocator::matrix()`。新增 `NmpcConfig` 保存时域、逐项尺度/权重、物理残差容差、求解预算和时效模式。模型/配置改变重建对象并废弃旧计划 |
| 周期输入 `CycleInput` | 任务与周期编号、相对任务时间、13维反馈、31个带时间参考、上次施加的 `ControlInput` 及其来源通过 `reset()` 或 `commitApplied()` 的执行记录进入本轮打包与日志。位置在世界系，四元数按 w/x/y/z 表示机体到世界的旋转，线/角速度在 FLU 机体系。数值被控体直接提供此格式，未来从现有 `RobotState` 接入时复用 `packState()` |
| 候选与执行记录 | `SolverResult` 含未验收的状态/输入计划、求解结束原因、迭代数、目标值、可用残差与耗时。`CycleResult` 含验收原因、物理残差和可选的第一步请求。`AllocationOutput` 已有四桨力、油门、缩放系数及 `achieved`。运行器记录实际推进被控体的四输入；未来接仿真或实机时明确区分分配估计与测得推力 |

问题布局固定为31个13维状态和30个四维输入，共523个标量决策变量。每组输入按前向力 [N]、滚转/俯仰/偏航力矩 [N·m] 排列。13条初态等式加30组13维 RK4 等式共403条；每段四条缩放前单桨推力双边界，共120条。完全浸没条件还逐一约束每个 RK4 子步的四个阶段及其输出浮心高度。数值检查使用同一组位置。代价按[学习路线 §0.12](MPC_LEARNING_ROADMAP.md#hippo-horizon-cost)逐项计算，末节点只计状态项。已知静止启动且上一输入为零才填零；后续首步变化一律相对上一周期实际推进被控体的输入。

#### 7.4.3 文件和关键函数

下表路径相对于 `src/rov_control_core`。公开声明放 `include/rov_control_core/nmpc/`，对应实现放 `src/nmpc/`。沿用已有 `Result<T>`、`Status` 和中文注释风格。独立数值入口放 `examples/`。在现有 `CMakeLists.txt` 设可选项 `ROV_CORE_BUILD_NMPC`（默认关闭），开启时构建 `rov_control_nmpc` 和 `hippo_nmpc_demo`。CasADi/IPOPT 依赖限于该可选目标，YAML 解析放在运行入口。

| 文件与函数 | 输入 → 输出 | 谁调用，保存什么，在哪里报错 |
|---|---|---|
| `nmpc_problem.h/.cpp` · `buildStepFunction()` | 名义模型与积分设置 → CasADi 单步函数，输出下一状态和各处浮心余量 | 初始化时调用。复用第1批参数字段、四元数乘法顺序、每子步归一化时机；符号表达式供自动求导，已有 Eigen `Rk4Predictor::step()` 供独立核对。试探点可能偏离单位四元数，归一化在近零区给出有定义的延拓，仅物理域内的结果允许验收 |
| 同文件 · `buildProblem()` | 单步函数、分配矩阵、推力曲线边界、权重 → 决策/参数索引、标量代价、全部约束及上下界 | 启动时调用；检查维数、尺度正值及分配矩阵可逆性。固定矩阵来自同一个分配器。两类速度分别在世界系比较水平速度、在机体系比较角速度。姿态项沿用路线 §0.10 的四元数正负号不变写法 |
| 同文件 · `packParameters()` | `CycleInput` → 求解器的周期参数向量 | 每周期检查尺寸、有限性、反馈/参考四元数和时间对齐；把初始反馈与首步变化的历史输入填入各自位置。缺输入来源或参考数量错误直接返回诊断 |
| `ipopt_backend.h/.cpp` · `IpoptBackend::create()` / `solve()` | 前者收问题结构和选项，创建可重复调用的 `nlpsol`；后者收参数和整条轨迹初猜，返回 `SolverResult` | 持有 CasADi/IPOPT 资源；每次求解只更新参数与初猜。记录原始退出状态和单调时钟耗时，可用时记录原始/对偶残差。插件加载、数值异常及预算耗尽均带原因返回。残差不可用时标为缺失 |
| `nonlinear_mpc.h/.cpp` · `NonlinearMpc::create()` / `makeInitialGuess()` | 前者收固定配置，组装问题、后端及 Eigen 预测器；后者收新反馈与上次已执行计划，返回整窗初猜 | 缓存由控制器持有。只对同任务、同模型且相邻的已执行周期移位，调用 `rollout()` 重算状态。过期时冷启动；数值初猜越出模型域时记录失败位置。首版只平移原始变量 |
| 同文件 · `compute()` / `validateCandidate()` | `compute` 收周期输入，按参数打包→初猜→求解→验证返回 `CycleResult`；验证收候选和本轮输入，返回物理残差与拒绝原因 | 仅 `Solve_Succeeded` 进入物理验收。检查标识、有限值和初态，再从候选的每个节点用 Eigen 单独走一步，比较下一节点全部13分量，核四元数范数、浸没余量、每桨缩放前需求。记录最差区间、分量、单位与容差；打靶等式按四元数分量原样核查，姿态代价的符号等价不能掩盖节点跳号 |
| 同文件 · `commitApplied()` / `reset()` | 前者收本次已接受计划的编号、已执行输入及来源，提交热启动缓存和历史输入；后者清缓存，按新任务的已知输入初始化 | 运行器只在成功施加后提交一次。同周期重复、收到过期编号或求解/分配/推进失败均不可把候选写成已执行。外部接入时可复用此执行回执边界 |
| `examples/hippo_nmpc_demo.cpp` · `loadScenario()` / `runScenario()` / `printSummary()` | YAML → 两份模型设置、参考与控制器；运行器把反馈/参考交给 `compute()`，通过后把第一步交给 `allocate()`，以 `achieved` 推进被控体并提交执行记录；输出逐次诊断及摘要表 | 运行器拥有被控体、任务时钟和内存中的周期记录。分别记录同时刻参考、上一窗预测、被控体反馈、请求/施加输入和求解状态。分配显著缩放、超域或下步推进失败时保留现场。所有教学结果直接显示在终端和正文表格 |

`config/hippo_nmpc_demo.yaml` 是本次闭环配置入口，标明模型配置来源和本工况覆盖值。初始化用 `LinePathPlanner::plan()` 及 `QuinticTrajectory::create()`，姿态参考直接取指向目标的水平姿态，预分配31个 `ReferenceSample`。ROS 订阅、执行门控和现有 PD 基线沿用其各自入口，第9轮再设计接线。README §16 记录实际构建命令、CasADi/IPOPT 及线性求解器版本、可运行配置与结果。接口依据核读官方文档的非线性规划接口与返回状态章节。[CasADi §4.5](https://web.casadi.org/docs/#nonlinear-programming) · [IPOPT 输出说明](https://coin-or.github.io/Ipopt/OUTPUT.html)

#### 7.4.4 怎么验证这批代码

1. **先单独验证后端。** 取路线 §0.16 的手算题，固定前向 8 N、俯仰和偏航力矩为零，目标滚转力矩 0.040 N·m，以滚转误差平方评分。真实调用 IPOPT，检查最优滚转力矩约 0.025584 N·m，1、3号桨到 2.6396 N。可用同一后端解两步无量纲题：两步输入分别为 a、b，总代价为 (a−1)²+(a+b−1)²+a²+b²；无界时最优为 (0.6,0.2)，分别限制在 [−0.4,0.4] 后最优为 (0.4,0.3)。这些数是解析对照，实施后填写实测解与误差。
2. **再验证预测和拒绝路径。** 在零输入、四轴脉冲、耦合姿态/速度、近浸没边界的有效点，比对 CasADi 和 Eigen 的一步输出、浮心余量，光滑域内用中心差分对照自动导数。再构造节点跳变、单桨超限、非有限值、过期、时限耗尽和复位的例子，核验报告的定位、缓存及执行次数。使用现有 CTest/GoogleTest 机制，正式用例集中于 `test/test_hippo_nmpc.cpp`。
3. **跑一个完整闭环。** 提议世界初始位置 (2,2,−0.5) m，滚转 +5°、俯仰 −5°、偏航 0°，速度全零，初始施加输入为零。沿 §7.1 的 12 s 参考加 3 s 保持，共300个 0.05 s 区间，30段预测、每段4个积分子步。参考设置最短时间12 s、限速0.10 m/s、限加速度0.10 m/s²，按既有轨迹函数复核总时间为12 s。数值试验的世界坐标盒建议取 (1,1,−1) 至 (3,3,−0.15) m，机体原点高度达到 −0.15 m 即停试。其余模型参数取现有预测 YAML，重力改用 Gazebo 世界值 9.80 m/s²，独立浮力保留 22.887711 N。两份模型名义参数一致。末2 s 每个采样点的水平位置误差范数 ≤0.025 m、水平速度范数 ≤0.015 m/s、滚转/俯仰和最短偏航误差各 ≤3°。运行器把最终反馈也纳入验收。
4. **把算法和时序分别测清。** 离线模式每次有效施加后推进任务时钟 0.05 s，单调时钟单独记录准备、求解、验收与分配及周期合计，统计中位数、95分位、最大值和超过50 ms的次数。离线推进完成只计数值结果。开启截止时间检查时，在分配后、实际提交前检查周期总耗时和解龄，超期就停止本次试验。两种模式均拒绝求解失败和物理复核失败。物理复核的各组容差、求解器容差/迭代预算随 YAML 和运行记录一起打印；实施时用解析与模型一致性用例校核。
5. **第8轮受控变化。** 复制名义配置，仅将被控体前向线性阻尼从 5.39 增至 7.007 N·s/m。对照同一时刻的预测/反馈、请求/施加输入、跟踪误差及耗时。另起一组单独改变桨限幅，两组改动分别与名义作比较。名义实验与截止拒绝已于 11-30 完成。第8轮已运行阻尼、桨限、偏航力矩变化权重与短时域四个独立变体。数值结果和复现方式见 [README §16.5](../README.md#nmpc-round8)，原30段配置保留作为名义比较基准。

<a id="nmpc-ros-design"></a>

### 7.5 第3批函数级设计 · 从数值运行器接入ROS/Gazebo（2026-12-02，已确认实施）

#### 7.5.1 本批解决什么问题

第1批提供给定输入后的运动预测，第2批依据代价和约束选择输入。本批把这个选择过程接到持续运动的Gazebo上，管理反馈时间、求解期间的命令、结果提交和停止。当前已有约100 ms求解耗时，20 Hz只是目标，不能靠把 `compute()` 放进定时器就达成。独立求解线程负责让ROS回调保持响应，后端求值优化负责缩短计算时间，两者分别验证。

保留13状态、四输入 `[Fx,Mx,My,Mz]`、0.05 s预测间隔、30段/1.5 s时域、4个RK4子步、原代价和硬约束。执行器仍是Hippo四推进器，外部8槽消息后四槽填零。任务仍为home内(0.40,0.15)m水平到点、12 s参考加3 s观察，深度只预测和监测。首版仍无松弛变量软约束。

| 现有模块 | 本批使用方式 |
|---|---|
| `StateAdapter::convert()`、`HomeFrame`、`packState()` | 复用坐标和四元数检查，保留反馈源时间；由世界线速度转换为13维预测状态的机体线速度 |
| `LinePathPlanner`、`QuinticTrajectory::sampleHorizon()` | 复用水平路径和31节点参考，按计划执行时刻采样，终点后保持同一目标 |
| `HippoDynamics`、`Rk4Predictor`、`NonlinearMpc` | 复用模型、求解和整窗物理复核；增加执行前短时间预测与后端求值模式，不改变现有离线示例的初态含义 |
| `HippoAllocator`、USTROV仿真桥 | 复用单桨物理分配、推力曲线和整组命令；分配后合力矩明确标为执行估计 |
| `PointTrackingNode` | 保留作PD对照；新节点复用其home、故障锁存、有限归零和单命令源约定；不同时启动，不把原姿态PD叠加到NMPC输出 |
| 真机、视觉融合、PX4、learning/L1 | 本批不接入，后续使用同一状态/输入/执行记录边界设计 |

#### 7.5.2 时间、并发和一次数据流

采用一周期提前规划。每个50 ms仿真控制边界发送本边界已验收的命令，然后为下一边界计算。等待期间保持刚发送的输入。工作线程独占 `NonlinearMpc`，ROS线程独占订阅缓存、任务状态、输出权和电机发布。队列容量固定，最多一份在算任务和一份待提交结果，不积压历史反馈。

```text
Odometry → StateAdapter → RobotState＋源时间 → packState
                                      │
已发布命令的时间记录 ─────→ predictAtApplyTime
                                      ↓
home目标 → 五次参考 → 求解任务快照 → 后台 NonlinearMpc::compute
                                      ↓
                整窗验收 → 结果信箱 → 分配与提交前检查
                                      ↓
         ROS线程在指定控制边界发布 → Gazebo桥 → 新Odometry
                                      ↓
                    发布记录 → 后台 commitApplied
```

具体教学时间线采用构造数值，不是新实验结果。设4.50 s已有一份反馈，当前四输入的分配估计为(0.34 N,0,0,0)。本轮计划4.55 s发布新输入。先在当前输入下预测4.55 s的状态，再给这个起点采样4.55、4.60、…、6.05 s共31个参考。假设后台38 ms完成整窗复核与分配准备，结果先等待。到4.55 s，任务、状态和时钟仍有效才发送第一步，并开始规划4.60 s的输入。若后台用了104 ms，到截止时节点已经归零锁存故障，4.604 s回来的结果作废。

因此送进优化器的13维初态在ROS入口中是“计划执行时刻的估计”，其来源保留最新测量、源时间、已发命令和预测时长；不能在日志中叫它原始反馈。已有离线入口仍直接使用反馈，二者由调用方区分。

所有时间先分清时钟域，再计算差值：

| 时间/编号 | 用途 |
|---|---|
| `state_stamp_ns`、`apply_stamp_ns` | ROS仿真时间，分别表示状态来源和计划发布时刻；参考相对时间由后者减任务起点得到 |
| `submitted_steady`、`finished_steady` | 单调墙钟，测从准备任务到返回、复核及分配的实际计算耗时 |
| `generation`、`cycle` | 无单位整数；任务代号和控制边界编号；与IPOPT内部迭代次数分开 |
| 实际发布时刻、下游反馈时刻 | 记录调度/传输误差和预测反馈对照，不以调用 `publish()` 代替推进器实测回执 |

初始候选计算预算为45 ms，为50 ms周期保留5 ms执行准备余量。发布边界另设最多5 ms的调度迟到容差并逐次记录，不能把它加给求解器继续计算；因此实际发布周期存在待测抖动，不声称每步严格等于50 ms。ROS时间决定模拟运动和参考，steady时钟决定计算预算和停止补发。仿真运行倍率及实际发布间隔单独记录，低倍率Gazebo完成任务不能记为墙钟20 Hz已达标。

状态消息通常不恰好落在边界。执行前预测按其源时间开始，使用带实际发布时间的分段命令历史补齐到计划时刻；缺历史、倒序或预测超过配置上限直接拒绝。历史只保留覆盖新鲜反馈所需的有界窗口。积分子步长度不大于原0.05/4=0.0125 s，复用相同模型和归一化规则。首轮假设仿真桥正常转发、推进器时间常数沿用当前0配置，桥延迟在Gazebo验证中测量；该命令历史只是施加输入估计。

主线程采用5 ms墙钟检查回调，只有50 ms控制边界改变正常输入；若发生停止/故障可立即归零。正常输入只在指定边界提交一次。候选提前到达先等待，超过计算预算、跨过允许发布区间或编号不匹配就拒绝。微小发布迟到也记入输入历史；比较执行起点时，将候选起点和最新反馈都用已知旧输入对齐到同一检查时刻，不能把两个不同时刻的状态直接相减。候选参考仍对应计划边界，允许的5 ms调度差是待测近似，不声称输入严格零延时。

实际代码伪流程为：

```text
onOdometry：校验 → 保存完整反馈和两种时间 → 建立一次home
onGoal：检查状态/目标/空闲 → 冻结轨迹 → 新任务号 → 零输入启动记录
onTimer：
  检查停止、时钟、反馈、活动盒、输出话题多源
  若任务已失效：归零，取消待发结果
  若有结果：确认任务号、计算耗时、物理复核、分配无显著缩放
  到控制边界：
    没有有效结果或执行起点偏差过大 → 归零并锁存故障
    有效结果 → 发整组电机命令 → 记录分配估计与发布时刻 → 回执给后台
    从新反馈和输入历史预测下一执行起点 → 采样参考 → 提交下一份任务
workerLoop：先处理复位/发布回执 → compute → 放结果信箱；不发布电机
```

启动时预建符号图和后端，再取得控制权限。首任务从已明确发布的零输入开始，第一份计划用于下一个边界。启动预热只计初始化耗时，不算执行过一次，也不写入热启动历史。首版活动任务期间拒绝不同新目标，要求先stop再发新目标，避免把尚未设计的运动中换轨迹掺入本批；重复目标不重启。原PD的运动中换目标能力保留在原入口。

#### 7.5.3 数据结构和所有者

| 新数据 | 内容、单位与所有者 |
|---|---|
| `AppliedInputSample` | ROS源域的实际发布时间ns、四维 `ControlInput`、估计来源字符串；ROS节点保存有界历史；前向力N、三力矩N·m |
| `ExecutionLimits` | 新鲜度、预测跨度、提交预算、发布迟到、执行起点误差容差；启动固定参数。候选反馈年龄20 ms、预测跨度70 ms、接收/时钟停滞250 ms；起点位置0.01 m、姿态3°、线速度0.02 m/s、角速度0.1 rad/s。都是首轮待验证参数，不是已测能力 |
| `NmpcJob` | 任务代号/周期、原反馈及源时间、计划执行时间、预测初态、31参考、steady起点；上次发布回执通过独立信箱交给worker；复制后只读，由工作线程消费 |
| `NmpcReply` | 原任务标识/时间、`CycleResult`、起点预测、计算完成时间；候选由后台生成，发布资格归ROS线程判断 |
| `PublishReceipt` | 同任务/周期、发布时刻、分配 `achieved` 和来源；发布成功后产生，后台在下一次compute前调用commitApplied；无接收确认时只称发布估计回执 |
| `NmpcRuntimeConfig` | 原模型与 `NmpcConfig`、任务/运行边界、求值模式、只算不输出开关；节点读取一次后固定，参数变化要求停止并重启 |

`CycleInput` 的字段布局可继续复用，注释扩展为“本次优化起点，来源由调用方记录”。`NonlinearMpc` 的历史仍只由reset/commitApplied改变，后台与主线程不同时访问同一对象；被拒绝的候选不进入已执行历史。

#### 7.5.4 文件、函数与调用关系

下列接口已实现，路径相对于 `ROV_Control/src`。声明采用 `.h`，实现采用 `.cpp`，延续现有中文注释及Allman风格。

| 文件/函数 | 输入 → 输出、内部状态、调用者及异常 |
|---|---|
| 修改 `rov_control_core/nmpc` 对应头/源中的 `NmpcConfig`、`SolverResult`、`IpoptBackend::create/solve` | 增加 `expand_functions` 求值选项与可缺失的函数调用次数/耗时统计。create在初始化设置CasADi展开选项；solve提取本机版本实际提供的统计，缺项不填0。保持原目标、约束、精度和Hessian计算方式；解释模式默认保留用于对照 |
| 修改 `rov_control_core/examples/hippo_nmpc_demo.cpp::loadScenario/runScenario/printSummary`，新增同文件 `runScheduledScenario()`，扩展原配置 | 读取求值选项、打印分项耗时并用同一名义工况对照。runScheduledScenario用显式事件时间模拟一周期等待，期间先用旧输入推进被控体，再在指定边界执行新输入或归零，保存输入历史并调用原compute/commitApplied；示例计算完成时间仅用实测值；38/104 ms分支由正式C++测试单独构造，不混入性能统计。继续使用现有示例，报告初始化与周期时间、峰值内存、首次求解和后续求解 |
| 新增 `rov_control_core/include/rov_control_core/nmpc/execution_timing.h`、`src/nmpc/execution_timing.cpp` · `predictAtApplyTime()` | 输入已校验模型、13维反馈及源时间、带时间的命令历史、目标执行时间和跨度上限 → 预测状态与累计模型域余量。纯计算、不保存时钟；分段调用Rk4Predictor，拒绝历史缺口/非有限值/超跨度/越出浸没域 |
| 同文件 · `checkSubmission()` | 输入job/reply标识、ROS和steady时间差、同一时刻的候选/最新估计状态、分配结果与运行门槛 → Status及各组误差。纯检查、不发命令；姿态用相对转角而非四元数逐分量距离；忙、晚到、错任务、显著分配缩放分别报原因 |
| 新增 `rov_control_ros/include/rov_control_ros/nmpc_worker.h`、`src/nmpc_worker.cpp` · 构造/析构、`submit()`、`takeResult()`、`acknowledge()`、`reset()`、`run()` | worker独占模型/NonlinearMpc、线程、条件变量、受锁保护的单槽任务/结果/回执。submit复制快照并返回已接收或忙；takeResult非阻塞取一次；acknowledge排入一次发布记录；reset提升代号使旧结果失效；run按复位、回执、任务的顺序串行调用核心。析构先停止接单再join，不持锁等求解结束 |
| 新增 `rov_control_ros/include/rov_control_ros/nmpc_node.h`、`src/nmpc_node.cpp` · 构造、`onOdometry()`、`onGoal()`、`makeJob()` | 构造加载固定配置并启动worker/ROS接口。onOdometry复用StateAdapter；onGoal复用home和路径函数、验证后创建任务；makeJob取一份反馈/历史快照、预测执行初态并采样参考。节点保存home、任务/阶段、输入历史、最新反馈、候选和输出权 |
| 同文件 · `onTimer()`、`acceptResult()`、`publishCommand()` | timer做时钟和运行检查、调度边界；acceptResult检查核心状态、计算耗时并调用allocate，将通过者暂存；publishCommand在边界调用checkSubmission再验时效和对齐后的起点，发8槽消息、记录estimated input、向后台回执。单线程ROS回调拥有全部发布权；worker永不接触publisher |
| 同文件 · `stopOutput()`、`onStop()`、`onReset()`、`prepareShutdown()` | 共用归零、旧任务作废与0.5 s有限零补发。stop保持已有FAULT；reset等归零和后台可复位后清任务/时间历史、保留home，不恢复旧轨迹。正常退出先归零和处理ROS发送，再等待后台结束；不声称可强制中断正在执行的IPOPT调用 |
| 同文件 · `checkState()`、`checkGraph()`、`publishDisplay()`、`publishDiagnostics()` | 复用现有检查语义，增加NMPC时效/时间对齐与执行起点检查。显示与诊断10 Hz并有界缓存；原始反馈、执行初态估计、未来预测分开标记；异常返回具体单位/阈值/周期 |
| 新增 `rov_control_ros/src/nmpc_parameters.cpp` · `loadNmpcConfig()`、`validateRuntimeConfig()` | ROS参数与原模型YAML → 类型化配置。沿用已核模型及重力9.80覆盖、原NMPC权重/边界；模型不在回调中读文件。校验预算、坐标、输入范围、积分设置和任务时长，拒绝运行中参数写入 |
| 将 `rov_control_core/examples/prediction_yaml.h` 移至 `include/rov_control_core/io/model_yaml.h` | 保留现有readCount/readScalar/readVector3/readModelParams输入输出和异常语义，两个示例及ROS配置入口共用。YAML只由消费者显式链接，基础数学库不增加ROS或文件读取依赖；旧示例include同步修改，不保留重复解析器 |
| 新增 `rov_control_ros/src/nmpc_main.cpp` · `main()`/`onSignal()` | 沿用当前单线程executor及退出信号流程，求解线程由worker拥有；停止响应不等待compute返回 |
| 新增正式用例 `rov_control_core/test/test_nmpc_execution.cpp`、`rov_control_ros/test/test_nmpc_node.cpp`，扩展原 `test_hippo_nmpc.cpp` | 纯计算对照、确定性时钟/伪求解器注入、延迟结果/停止/多源/只算模式和真实后端回归；测试夹具不成为运行时替代求解器 |

构建与入口同批修改：core/ros的CMake与package依赖导出可选NMPC目标；ROS设置 `ROV_ROS_BUILD_NMPC`，关闭时原PD/预览可独立构建。新增 `rov_bringup/config/hippo_nmpc.yaml`，保存模型文件位置、求值模式、任务与时序门槛。新增XML `launch/nmpc.launch` 和 `launch/hippo_nmpc.launch`，后者沿用原Hippo启动方式include Gazebo与spawn_vehicle，不启动mixer或PD。新增 `rviz/nmpc.rviz` 显示参考、实际、预测与状态。

正式接口沿用 `/<vehicle>/odometry`、`/<vehicle>/goal`、`/<vehicle>/thruster_command`；新节点服务 `/<vehicle>/nmpc/stop`、`reset_fault`，诊断/计划/实际/预测在该节点私有命名空间。只算模式不创建电机publisher、不取得输出权，返回候选但不commit为已执行；每份影子任务以明确的零输入假设冷启动，只用于无其他命令源的初始联调，不能假装对任意外部控制进行真实预测。

#### 7.5.5 计算时间、异常与验证顺序

1. **先测后端原模式和展开模式。** `IpoptBackend::create()`已支持可选CasADi展开，默认关闭。MX表达式展开成SX可能缩短重复求值时间，同时增加内存。首轮只比较这项，使用原523变量问题、完全相同的代价/约束/容差与名义工况。记录目标/约束及导数一致性、验收结果、总耗时和内存，再决定ROS配置选哪一项。依据为[CasADi §4.2](https://web.casadi.org/docs/#converting-mx-to-sx)，12-02已实测原模式与展开模式，结果见README§17.4；收益不足，保留原模式。若45 ms计算预算仍达不到，先完成只算和故障路径，给出实测瓶颈，再决定编译求值、求解器替换或周期调整；这些进一步改造未并入本次实施清单。
2. **验证带等待的数值闭环。** 复用现有示例加执行调度模式，源反馈、当前保持输入、下一边界计划与首步变化历史逐一对齐。与原离线模式分别报告，不把加入一周期预测后的结果冒充原结果。用人工可控时钟测试38 ms按边界提交、104 ms拒绝；证明被控体等待期间仍推进、超期输入执行次数为0、停止后返回的旧结果不改变历史。
3. **验证ROS只算和运行异常。** 先核发现/状态/参考和RViz，随后注入求解未返回、NaN、单桨越界、错任务、反馈缺失、ROS暂停/倒退、多发布源。停止服务进入回调后立即失效旧任务并发零，实际端到端停止延迟要测；预期本机从请求发送到收到首条零命令不超过50 ms。重置不自动重启，无法及时中断后台不影响主线程归零。
4. **满足计算预算后运行Gazebo闭环。** 使用第2批相同名义模型、任务和验收值，仿真持续运行；实际启动反馈作为初值记录。如需设定(2,2,-0.5)m及±5°初始姿态，在自身测试入口调用已有仿真服务完成，先暂停设状态/清零再开始，不修改外部模型文件。接受目标时记录真实姿态/速度；与设定不符时重新初始化或将实际初态列为工况差异。
5. **验收与单项变化。** 名义任务12 s加3 s，末2 s每个有效反馈点含终点满足水平误差≤0.025 m、水平速度≤0.015 m/s及三轴姿态误差各≤3°。全部已执行步须通过整窗/分配/时效检查，无错任务或过期提交。统计计算和发布间隔的中位数/95分位/最大、超期/拒绝数量、状态龄、预测与反馈差；完成名义后只将桨上限0.40改0.18做一个独立工况。第10轮再作完整PD对照和诊断总结。

首版失败策略统一为零命令并锁存故障，停止后的机体仍可因惯性和浮力运动；不自动切PD或无限保持旧推力。深度−0.15 m停止、模型浸没边界、活动盒和多源检查沿用现有定义。执行起点误差/调度门槛失败记录原始值，调整需说明原因，不能在运行中静默放宽。

所有新构建/install、性能诊断及临时测试产物放工程树外唯一临时目录，完成验证立即清理。正式C++回归源码保留；结果集中在README，课堂说明集中在学习路线，不另产CSV或过程报告。本节已由用户“开始执行”确认并实现。正式测试、原/展开测时、带等待数值闭环与Gazebo只算已运行，见README§17。实际20Hz预算仍未满足，因此Gazebo控制输出及其名义/限桨验收尚未执行。


<a id="nmpc-jit-design"></a>

### 7.6 第9轮补充设计：为名义闭环做一次编译求值对照（2026-12-03，已确认实施）

本节记录原50ms问题的JIT设计与对照。随后已转入§7.7的100ms可见Gazebo任务配置，当前使用该节及README§17.7。

**项目目的和范围。** 用户通过CoAI提醒，当前工作服务于“能理解、修改、诊断的四输入名义NMPC，完成Hippo任务，并为learning-based MPC及L1+MPC提供可比较基线”。本补充只做一次保持原数学问题的求值方式对照；通过后转入§7.5已设计的Gazebo任务验收，不把求解器调优发展成独立课题。20Hz是现行工作点，45ms仍是该配置的执行预算；若本次仍未达到，下一项按任务跟踪/姿态/约束效果与目标机开销比较采样周期或后端，不自动扫描更多编译开关，不修改阈值后仍声称原20Hz达标。

**证据。** README§17.4的一次约100.85ms求解中，雅可比/Hessian求值约21.87/62.83ms。12-03只读确认本机已有CasADi3.7.2的shell importer插件与gcc，未安装新工具、未编译新代码。核读[CasADi文档§5](https://web.casadi.org/docs/#generating-c-code)及3.7.2源码[function_internal.cpp](https://github.com/casadi/casadi/blob/3.7.2/casadi/core/function_internal.cpp)、[oracle_function.cpp](https://github.com/casadi/casadi/blob/3.7.2/casadi/core/oracle_function.cpp)的JIT相关函数、[shell_compiler.cpp](https://github.com/casadi/casadi/blob/3.7.2/casadi/solvers/shell_compiler.cpp)的构建/卸载。默认图求值可替换为生成C并编译的函数，IPOPT继续求同一个NLP；性能待实测。自动生成C为构建产物，自研入口保持C++。

**复用与数据流。** 复用buildStepFunction/buildProblem、packParameters、makeInitialGuess、整窗复核、分配、worker和提交门槛。初始化：原模型/配置→CasADi表达式及导数→可选JIT编译→IpoptBackend；每周期：原反馈/参考/历史输入→相同solve接口→原物理与时序检查→原执行链。编译仅发生于初始化、取得输出权之前；每周期不编译。固定13状态、四输入[Fx,Mx,My,Mz]、30段×50ms、4个RK4子步、权重、精度、精确Hessian及单线程设置；expand_functions仍为false。

| 文件/函数 | 输入输出、内部状态与调用关系 |
|---|---|
| `rov_control_core/include/rov_control_core/nmpc/nmpc_problem.h`的NmpcConfig | 新增`jit_functions=false`与`jit_working_directory`字符串；前者选择求值方式，后者指向本次工程树外的专用运行目录。两者启动固定，无物理单位；旧配置缺字段仍走原模式 |
| `rov_control_core/include/rov_control_core/nmpc/ipopt_backend.h`、`src/nmpc/ipopt_backend.cpp`的`makeBackendOptions(config)`（新增） | 配置→Result<casadi::Dict>，无内部历史；复用原IPOPT选项，JIT时核验Linux、编译插件、专用目录存在及其规范化路径等于进程当前目录，拒绝普通源码工作目录。固定shell/gcc、优化标志-O1，保留默认浮点语义；不开放任意shell字符串。由create及正式一致性测试调用 |
| 同文件`IpoptBackend::create/solve` | create调用上述函数并创建nlpsol；求解器对象继续持有函数和动态库。JIT构建/加载失败时返回初始化失败及编译错误，不静默回退。solve的输入、输出、状态、统计和结果验收不变；原模式与JIT使用相同初猜和在线参数 |
| `rov_control_core/examples/hippo_nmpc_demo.cpp`的loadScenario/main及配置`hippo_nmpc_demo.yaml` | 读取两字段，记录模式、初始化耗时；保留原runScenario/runScheduledScenario。对照运行分别使用独立进程，峰值RSS不串组；原配置默认不启用JIT |
| `rov_control_ros/src/nmpc_parameters.cpp`的loadNmpcConfig、`src/nmpc_node.cpp`的构造日志、`rov_bringup/config/hippo_nmpc.yaml` | 读取启动参数传给同一核心，启动日志标明求值模式；模型/轨迹/worker/执行器时序不变，默认仍只算和原求值。测试通过后才选用JIT运行配置 |
| `rov_bringup/launch/nmpc.launch`、`hippo_nmpc.launch` | XML增加并透传jit_functions与runtime_dir；nmpc节点cwd设为该目录，并把同一路径传作jit_working_directory。默认原模式可用/tmp；启用JIT必须由运行命令先mktemp创建独占目录，不使用普通/tmp根目录作为JIT工作区 |
| 扩展现有`test/test_hippo_nmpc.cpp` | 在相同输入下比较原/JIT的目标、约束、梯度、雅可比及拉格朗日Hessian，采用绝对+相对浮点容差；再比较实际求解的首步输入、目标和物理验收。包括配置路径拒绝和正常/失败退出的临时文件清理；不创建新的过程测试项目 |
| core的CMake/现有运行说明 | 为JIT用例设定工程树外的测试工作目录；构建范围仍可选NMPC，无新增第三方依赖。运行说明生成独占临时目录、用绝对配置路径启动、退出清理，所有者及删除范围可核对 |

**为什么要明确工作目录。** 3.7.2的OracleFunction::jit_dependencies生成依赖源码时使用当前目录，不能仅设置jit_options.directory就声称所有源码已重定向。运行入口以专用临时目录作为cwd；后台库不修改全进程cwd。源码、对象及动态库都留在本次目录，CasADi正常卸载时清理自己生成的文件，外层运行命令在进程退出后删除已解析且核验归属的目录。唯一目录和JIT随机文件名避免相互覆盖。若进程被强杀，外层清理仍需执行并复查。后续Pi需在ARM机器原生编译，当前x86产物不作为可搬运部署文件。

**实施中的一次修正。** 原提案固定`-O3`；实际30段问题生成约12MiB C源码后，GCC编译超过14分钟仍未返回，终止该次初始化。为完成同一问题的对照，将固定编译标志改为`-O1`，重新验证一致性；没有修改数学表达式、精确Hessian、浮点语义或控制时效设置。不把被中止的-O3运行记录为控制性能结果，也不继续扫描更多编译选项。

**最小验证顺序和去向。**

1. 原/JIT函数与真实求解一致性、初始化失败和清理检查；涉及核心构造的既有回归通过。成功只证明求值替换正确。
2. 同一名义配置原/JIT各跑300步，比较首次及后续总耗时、45ms超期数、导数求值时间、初始化时间、内存和原任务误差；启用带等待模式及截止检查确认执行资格。原/新结果都保留，不用中位数代替超期判定。
3. 若候选在该名义测试中达到预算且误差/约束验收通过，接回已实现ROS节点。按§7.5运行原Hippo名义水平到点、停止及单桨上限0.40→0.18一个变化；实际反馈/发布间隔与参考、预测并列，Gazebo中的求解与门槛仍逐步检查。只有该闭环任务完成才算推进了应用交付。
4. 若仍超期，记录一轮结果并结束本次求值优化。下一项根据任务跟踪、姿态和输入变化选择采样周期/后端的有判别力对照；现行50ms配置的拒绝逻辑继续保留。本批不自动扩展acados、近似Hessian或硬件迁移。

本节已由用户“继续工作，加快速度”确认实施。编译求值配置、后端、数值入口、ROS参数和XML启动已接入；108项正式测试通过，包含函数/导数/首步输入一致性和临时文件清理。完整30段名义任务原/JIT各300步，中位数103.878/23.724ms，JIT仍有3次超过45ms，跟踪结果到打印精度一致，结果和实际函数数据流统一见README§17.6。按上述第4项结束本次求值优化，未打开Gazebo控制输出；下一项围绕任务效果选择更新周期或后端。交付后由用户沿一周期解释一次输入选择，并独立修改一个权重/约束或模型参数，学习掌握状态另记路线§0.5。临时产物清理，结果只回写README，不新增CSV或阶段报告。

### 7.7 可操作的仿真控制器与实机接续（2026-12-03）

用户明确最终用于实际ROV，Gazebo实验要显示窗口。当前交付围绕“发一个home水平目标→看到运动→诊断→停止”组织。复用§7.3–7.6已批准的C++实现，本次只改现有ROS YAML和XML launch；没有新增控制函数、改变执行所有权或加入松弛变量。

| 文件/接口 | 输入、行为与边界 |
|---|---|
| `rov_bringup/config/hippo_nmpc.yaml` | 当前任务采样100ms、15段、RK4每段8子步、计算预算90ms、最大发布迟到10ms、预测跨度120ms；仍覆盖1.5s，积分子步仍12.5ms。跟踪/输入阶段权重乘2、变化项除2、终端总权重保持。它与原50ms配置属于不同离散问题 |
| `hippo_nmpc.launch` | `start_controller`和`start_simulation`启动时固定。先controller-only完成JIT，再simulation-only打开GUI并生成机器人；复用已有nmpc和外部world/spawn入口，单一命令源。默认shadow=true，实际仿真输出需显式false |
| 原`onOdometry/onGoal/makeJob` | 实际反馈/目标→13状态执行起点估计、16个参考、上一已发布输入，历史与时间职责沿用§7.5 |
| 原worker/compute/allocate/publishCommand | 快照求解→整窗物理复核→四桨分配→时效/起点检查→只发布首步→提交输入历史；90ms截止仍拒绝迟到候选并归零 |
| 原stop/reset/display/diagnostics | 保留取消、首因、参考/实际/预测区分；停止清参考/预测，复位不自动续跑。world reset会影响外部生成实体和反馈链，独立实验采用完整重启 |

实跑名义和限桨复跑满足既定末窗跟踪指标，限桨首次在周期145无及时结果而停止，不能略去该失败。实际初态因发目标前自由运动而不同，不用微小误差差异判断限桨改善性能。参数、起点、样本口径、构建及操作集中README§17.7。

**实机复用边界。** 可沿用参考生成、优化求解与整窗检查的框架。当前预测方程的具体模型、物理参数、分配关系和全部 NMPC 参数面向 Hippo 仿真。实验室四桨与八桨分别建模、校准和重新整定，并各自验证状态源、执行器和周期预算，见[实艇接入条件](../README.md#nmpc-gazebo-use)。当前 ROS 入口要求 `use_sim_time=true`。下一批据真实接口完成函数级设计后再改代码。2026-12-03按用户追问重新明确阶段：十轮现为第10轮整体收尾，讲解和三批实现已交付，验收缺项保留在学习路线§0.21（同条件PD比较、个人独立诊断及已有时序问题）；目标机测时/融合/执行器属于后续部署，不作为延长这十轮的新前置条件。

<a id="ego-rov-design"></a>

### 7.8 单艇水平 EGO 重规划与 Hippo NMPC（2026-12-06，A 批开始执行）

**任务。** 操作者照旧发一个 home 水平目标。艇已在运动时，测试场景在地图中揭示一根原先未报告的立柱。系统保留目标、修正剩余路线，在约定的控制边界接上新轨迹，实际艇身绕过立柱。A 批固定 S 弯已接入现有四桨模型并完成水平跟踪实验，见 §7.8.6。B/C 计划使用人工二维占据图和 Gazebo 真值，深度沿用监测。

#### 7.8.1 复用哪些 EGO 模块

单机算法依据为官方 [ego-planner 固定版本](https://github.com/ZJU-FAST-Lab/ego-planner/tree/bfda51284c8c1b476043255a8145ef925a3778a5)。ROS 2 工程依据为原作者指向的 [ego-planner-swarm / ros2_version 固定版本](https://github.com/ZJU-FAST-Lab/ego-planner-swarm/tree/23a8d5a191711dd65633df689bd00f55d4dea8f9)。该分支用 ament/rclcpp，README 使用 Humble 包名。拟在独立目录固定上游提交，保留上游许可及改动来源。先用 Jazzy 做选定依赖的构建和无电机样例，再接本工程。未在本机编译该分支。

| 上游位置 | 原理 | 本项目的处理 |
|---|---|---|
| `plan_manage/planner_manager.cpp`、`ego_replan_fsm.cpp` | 原版由起终点或航点生成全局多项式参考，沿它取局部目标，必要时调用 `reboundReplan()`。 | 保留局部目标、碰撞触发、前视不足触发和接续逻辑。有先验地图时增加全图二维 A* 选择通道；局部样条处理可跟踪性及新报告的障碍。 |
| `path_searching/dyn_a_star.cpp`、`bspline_opt/bspline_optimizer.cpp` | 初始曲线遇碰撞时，A* 为受影响区段找一条绕行引导线。优化器从引导线提取推开控制点的方向，用 L-BFGS 同时处理平滑、净空和运动限制，必要时调整时间再细化。 | 保留 rebound 优化及引导思路。A* 限制在 XY 平面，禁止对角穿墙角；优化变量只开放 XY，固定所有控制点的 Z。关闭多机代价、三维随机扰动或将扰动限制在平面。输出逐段复核。 |
| `bspline_opt/uniform_bspline.cpp`、`traj_utils` 中使用的轨迹数据 | De Boor 算法按时刻求位置，导数样条给出速度、加速度。原版初始化按位置和边界导数作 QR 拟合。 | 复用控制点、节点向量与求导语义，规划端和采样端用同一节点约定和金标准测试。首末端及接续处显式固定边界自由度，再用求值结果检查，不能把拟合本身当成严格接续。 |
| `plan_env/grid_map`、`traj_server.cpp`、飞控及多机节点 | 地图层提供膨胀占据查询；轨迹服务器把样条求值为瞬时 `PositionCommand`，包含无人机航向策略。 | 地图换成可接人工图的二维查询。保留轨迹服务器的采样原理，采样位置改到 NMPC 参考窗口。无人机位置控制器、姿态推力映射、相机建图、集群通信和上游急停轨迹不接入。 |

已核实两个移植细节。ROS 2 分支的 `traj_utils/msg/Bspline` 有 `order/traj_id/start_time/knots/pos_pts` 等字段，缺少本机的任务、基准轨迹版本及地图标识。状态机部分使用独立构造的 `rclcpp::Clock().now()`；接 Gazebo 后，所有轨迹时刻改取节点 ROS 时钟，计算耗时继续用 steady clock。启用 `use_sim_time` 对独立构造的系统时钟不起替代作用。[原样条消息](https://github.com/ZJU-FAST-Lab/ego-planner-swarm/blob/23a8d5a191711dd65633df689bd00f55d4dea8f9/src/planner/traj_utils/msg/Bspline.msg) · [原状态机](https://github.com/ZJU-FAST-Lab/ego-planner-swarm/blob/23a8d5a191711dd65633df689bd00f55d4dea8f9/src/planner/plan_manage/src/ego_replan_fsm.cpp) · [原轨迹服务器](https://github.com/ZJU-FAST-Lab/ego-planner-swarm/blob/23a8d5a191711dd65633df689bd00f55d4dea8f9/src/planner/plan_manage/src/traj_server.cpp)

#### 7.8.2 水下参考的物理含义

世界系沿用 `map`，机体系 FLU。第一版是前进、水平转向、低流速的 Hippo 仿真，规划面取本次任务的起始世界 Z。场景中的立柱覆盖艇可能经过的深度范围。二维地图不给出垂直穿越能力。将不可通行区按艇体平面外接半径及跟踪余量膨胀一次，工作空间边缘同样留余量。首版未知格和图外均按不可通行处理。弯曲段逐段验证，例如转换成 Bézier 子段后用控制点凸包检查占据格，有歧义就继续细分，达到容差仍不明确则拒绝。只查控制点或 16 个参考点会漏掉两点之间的切角。

对前进且水平速度足够的曲线，参考航向取水平速度的切线方向：

\[
\psi_d=\operatorname{atan2}(v_y,v_x),\qquad
r_d=\frac{v_x a_y-v_y a_x}{v_x^2+v_y^2}.
\]

\(v_x,v_y\) 是样条在世界 XY 两轴的速度（m/s），\(a_x,a_y\) 是相应加速度（m/s²）。\(\psi_d\) 为参考偏航角（rad），\(r_d\) 为该航向的变化率（rad/s）。参考横滚、俯仰为零时，\(r_d\) 也是参考机体 Z 轴角速度。传给控制器的是 `q_WB_des` 与 `omega_B_des=(0,0,r_d)`，角度跨 ±π 时用连续角或四元数处理。在低速段保存连续航向边界；起步朝向差大时先在有净空的位置生成有限角速度、角加速度的转向段，末端消速后保持末航向。低速航向段须作为同一时间表的显式信息传递/保存，任意时刻重复采样有唯一结果。明显侧滑或有流时，速度切向与艇首方向会分开，届时用实测侧滑与水动力另选参考航向。

对弯道同时检查水平速度、切向/法向加速度、偏航角速度及其变化率。四输入为前向力和滚转、俯仰、偏航力矩，无法独立给侧向推力。急弯先延长时间或扩大转弯半径，再从原接续边界生成并复核，避免整段缩放连起始速度也一起改变。先用现有运动限制做候选，结合 Hippo 预测、分配后桨力/限桨工况和实际跟踪包络验证可用范围。只有几何曲线和分轴速度/加速度合格，还不足以签发四桨可执行结论。

#### 7.8.3 Jazzy 接口与函数分工（拟议名）

保留现有 `/uuv00/goal`（home 坐标）、`/uuv00/odometry`、`/uuv00/nmpc/stop` 和 `/uuv00/thruster_command`。由控制节点复用 `HomeFrame` 把目标转到 `map` 一次。新增规划进程无电机发布者。参数用 YAML，启动沿用 XML `.launch`。原 `hippo_nmpc.launch` 保留直线基线，通过显式选项启动规划实验。

| 拟新增或改动的位置 | 函数、输入输出及所有权 |
|---|---|
| `rov_control_core/planning` 下的 `spline_reference.h/.cpp`、`reference_schedule.h/.cpp` | `SplineReference::create()` 从次数、控制点、节点向量、航向段及时间边界校验并缓存导数；`sample()` 从曲线局部时间返回含位置、速度、加速度、姿态和角速度的 `ReferenceSample`。`ReferenceSchedule::sampleHorizon()` 按各绝对执行时刻选活动段或已排定的新段，统一写回**自任务起点**的 `t_from_start_s`；`stageCandidate()` 校验基准版本、边界与时刻。直线模式复用 `QuinticTrajectory`。核心层只有普通 C++ 数值/时间值，不引 ROS 类型。 |
| `rov_local_planner` 新包，`planar_grid.h/.cpp`、`ego_planar_planner.h/.cpp`、`local_planner_node.h/.cpp` | `PlanarGrid::fromGrid()` 解析米制原点、朝向、分辨率和占据策略，输出不可变快照；`isSegmentFree()/checkSpline()` 统一膨胀和越界口径。`EgoPlanarPlanner::plan()` 接快照、世界系起始位置/速度/加速度、边界航向/角速度、局部/最终目标及 ROV 限制，调用固定的 EGO 搜索/优化代码，返回候选或具体失败原因。`LocalPlannerNode::onGrid()/onPlanRequest()` 接收地图、在独立计算线程使用请求指定的快照；工作期间保留最新请求，过期回复带失败状态。 |
| `rov_planning_msgs/srv/PlanLocalTrajectory.srv`（异步调用） | 请求带会话/任务号、请求号、所接的基准轨迹版本、地图标识、frame、预定生效 ROS 时刻、起始边界和目标。响应原样回带标识，增加成功/原因、有效时域、位置样条、低速航向段及末端类型。位置单位 m、节点时间 s，位置/导数向量属 `map`。协议覆盖短制动或终点保持。地图走 `nav_msgs/OccupancyGrid`，建议话题 `/uuv00/planning/map`，完整快照可靠、transient local、深度 1。一次仿真实验以内用源端唯一递增的地图戳标识内容，重启或时钟回跳作废旧会话。 |
| 原 `rov_control_ros/nmpc_node.h/.cpp`、`nmpc_worker.h/.cpp`，原 `rov_bringup` 配置、启动、RViz | `onGoal()` 建立一次任务；新增规划模式并异步请求。`onPlanReply()` 只登记候选。`makeJob(apply)` 复用 `predictAtApplyTime()` 和 16 点窗口，工作快照增加参考时间表版本。`acceptResult()/publishCommand()` 按任务、控制周期、适用参考版本及实际发布时间复核；`publishDisplay()` 读取同一时间表。复用现有 worker、CasADi/IPOPT、`HippoAllocator` 和发布回执。局部换轨延续已发布输入历史；停任务才作废整代。`nav_msgs/Path` 用于显示，人工地图发布和揭示障碍可先由实验夹具完成。 |

当前 `NmpcNode::onGoal()` 按配置把已验收的新任务生成为直线五次时间轨迹或固定 S 弯三次样条，活动任务拒绝改目标；它还是清输入历史、重新置零和启动后台的入口。运动中绕障与原目标共用同一任务号，区别于再次调用这个入口。现有 NMPC 打包代码读世界系 XY 位置、XY 速度、参考四元数、参考机体角速度。加速度用于边界接续、求航向角速度及可执行性诊断，现有跟踪代价不读取加速度。碰撞也不在当前 NLP 的硬约束内。[任务、作业和发布](../src/rov_control_ros/src/nmpc_node.cpp) · [实际打包和硬约束](../src/rov_control_core/src/nmpc/nmpc_problem.cpp) · [执行时间与起点检查](../src/rov_control_core/include/rov_control_core/nmpc/execution_timing.h)

地图更新由规划进程和控制节点共同订阅。栅格解析、膨胀和线段占据查询放在可独立链接的 C++ 库，两端使用相同参数。规划进程检查候选参考曲线。控制节点收到新图时检查已排定的剩余轨迹并触发异步请求；收到求解结果时，按最新快照对短时预测艇身扫过的区域做保守检查，避免实际预测切进内弯。该检查计入原控制预算，记录使用的地图版本；发布前若地图版本改变，须重新确认下一步仍可执行。预计净空不足时，只有已复核且仍可执行的制动段可以接替；无法及时生成有效控制指令时走现有故障处置。预测误差所需的裕度通过 Gazebo 真实艇位与障碍几何逐步确定。

#### 7.8.4 运动中接续、失败与记录

1. **触发和预留。** 目标启动、地图变更使剩余轨迹可能碰撞、或短轨迹即将耗尽时申请规划。初次从有效反馈建立起始边界，静止起步才取零速度。运行中在未来控制边界预留切换点，取旧参考在该点的位置、速度、加速度和航向边界；用最新反馈检查跟踪偏差。超出可接范围时从可验证的减速/重新捕获状态规划。等待规划时仅执行仍有净空且来得及停车的旧前缀。较远切换点取自旧参考，现有状态外推仍遵守 120 ms 上限。
2. **接收和承诺。** 切换前比较新旧轨迹的位置、速度、加速度、航向和角速度；复核最新地图上的旧前缀、新曲线、艇体余量、有效时域和可停车段。地图有更新时对新图复核或重新请求。规划返回只进入候选区；在控制边界完成旧首步发布之后、构造下一作业之前，原子安装已验证的时间表。一个作业的 16 个样本使用同一不可变时间表，跨过切换时刻的窗口可以含旧前缀和新后缀。仍在运行的旧解按执行时刻及适用版本验收，禁止过期结果覆盖新轨。
3. **时序算例。** 若约定仿真时间 4.30 s 换轨，4.20 s 边界发出本拍命令后就要准备 4.30 s 的首步。新候选必须在相应 `makeJob(4.30)` 快照冻结前到达并完成检查。该窗取 4.30、4.40、…、5.80 s 共 16 点。4.30 s 才收到的新样条已错过这次接续；如果仍有安全前缀，另选边界重新对齐。90 ms 是原 NMPC 计算/复核预算，规划异步、独立计时；同机并行仍需测 CPU 争用。
4. **失败和终点。** 每份可执行计划应在已知自由区保留可达的减速终点或已验证的制动备选，并在到达最后可制动边界前决定是否换轨。局部段末速度非零时须有有效后继或制动段覆盖预测窗；只允许在终端为零速、零加速时延长保持。无绕行解则在仍能停车时执行制动。控制超期、状态无效或人工 stop 继续走既有归零/故障链，并作废未执行轨迹；发布零输入与运动中的艇已经停稳是两件事。新图若使停车也不可行，单独记录该次失败。
5. **日志。** 记录任务/请求/轨迹/地图号，地图更新时间、规划请求/返回、生效时间，拒绝原因，切换前后参考和同刻反馈，控制窗参考/预测/实际轨迹，最近艇身净空、通过时间、横向及时刻对齐误差，四桨分配估计及饱和、规划耗时和 NMPC 超期。净空用仿真障碍真值与实际艇身计算，和规划图上的预计净空分开。

#### 7.8.5 分批实施与验收

| 批次 | 操作者能看到什么 | 能区分成败的检查 |
|---|---|---|
| A　固定曲线与参考窗口 | 先在 Jazzy 独立核验上游样条依赖；无障碍预置一条缓 S 弯，RViz 对照参考和 16 点预测，随后在可见 Gazebo 走一次 | 解析直线/已知曲线、导数差分、航向跨 ±π、低速起停、跨段采样与原直线回归。检查弯内实际横向误差、偏航和饱和；若固定曲线也跟不上，先解决参考及速度范围。 |
| B　地图和 EGO 规划预览 | 人工地图摆一根柱，保持同一起终点。RViz 显示膨胀区、A* 引导、优化后的样条、明确的无解/制动状态 | 空地图、可绕行、通道窄于艇身、完全封路。所有可签发段须通过连续曲线净空复核。用 A 中已验证的速度范围做固定障碍闭环。 |
| C　运动中揭示障碍 | 操作者仍只发一次目标。可见 Gazebo 中在约定时刻报告场景里原有的障碍，观察切换点、实际艇身、停车或到达 | 同初态、同目标、同揭示时刻，对照先制动再规划与运动中接续。另注入迟到/乱序、规划失败、规划时 stop 和限桨。检查零过期命令、零碰撞、峰值接续跳变、绕障段误差与耗时，并报告 NMPC 超期次数。 |

B/C 正式运行前记录活动盒、几何足迹、地图分辨率、跟踪裕度、接续容差及实测制动距离。原 YAML 的 0.10 m/s 与 0.10 m/s² 是参考运动上限，弯道/制动范围由同一 Hippo 工况验证。直线末窗 2.970 mm 及限桨首次周期 145 超期按 README §17.7 的原口径。12-06 用户要求从 A 批开始执行；B、C 的接口和验收用于后续开发。

C 的地图输入应写明：规划器先收到一张将柱位标为自由的人工图，到揭示时刻才收到将该处改为占据的新图，Gazebo 中的柱始终存在。这测的是延迟报告对换轨的影响。若另测未知区探索，初始地图须显式标为未知，并按首版未知格不可通行的策略另设场景。

#### 7.8.6 A 批文件和函数，按一次任务阅读

1. `rov_bringup/launch/hippo_nmpc.launch → nmpc.launch` 透传 `reference_mode`。缺省为 `line`；显式选 `fixed_s` 进入固定曲线实验。`hippo_nmpc.yaml` 提供偏移比、起步速度和朝向容差。`rov_control_ros/src/nmpc_parameters.cpp::loadNmpcConfig()/validateRuntimeConfig()` 在启动时检查配置。
2. `rov_control_ros/src/nmpc_node.cpp::onGoal()` 用既有 home 变换把目标转为世界系；固定曲线模式将实测速度和姿态交给 `LinePathPlanner::plan()` 检查前进起步条件。起点为此时实测艇位，目标为变换后的 XY 与起点 Z。此处的直线只提供弦方向、长度和端点。
3. `rov_control_core/include/rov_control_core/planning/spline_reference.h` 声明曲线持有的数据；`src/planning/spline_reference.cpp::SplineReference::create()` 在弦上安排十个控制点，中间两个向左右各偏移弦长乘偏移比。首末各三点重合，保证静止起停；用控制点凸包检查活动盒，用一至三阶差分选择满足速度、加速度、可选 jerk 和偏航速度界的保守节点间隔。A 批限定在低速、有限起始航向误差下前进。道路障碍、任意控制点消息和运行中换轨属于 B/C。
4. `evaluate()` 按所在节点区间计算三次基函数及导数；`sample()` 把段内导数换成每秒的速度、加速度，按世界速度切线给航向和机体偏航角速度。静止端点从相邻直行段取得唯一朝向。`arcLength()` 积分速度范数供沿线里程记录。`timed_reference.h/.cpp::sampleHorizon()` 是直线和样条共用的整窗入口；传入预计执行的任务时间，以 0.10 s 采 16 个 `ReferenceSample`。跨过终点后位置和姿态保持，速度和加速度为零，时间继续递增。
5. `NmpcNode::makeJob()` 把实际输入历史预测到同一执行时刻，再把预测初态和参考窗送到 `NmpcWorker`。`nmpc_problem.cpp` 打包水平位置/速度、姿态及机体角速度供 IPOPT 求解。`acceptResult()/publishCommand()` 检查执行时刻、约束和反馈，按分配结果发布第一步推力并记录。每 100 ms 重复；`publishDisplay()` 另从同一参考读整条曲线，`publishDiagnostics()` 报告模式、轨迹时长、周期、耗时与施加估计。

**数据例（数学库实跑）**。取世界起点 (2, 2, −0.5) m、艇首沿世界 +X、前方目标 0.40 m，偏移比 0.14。两侧控制点各偏移 0.056 m，曲线总时长 23.706539 s。若下一条命令的预计生效时间距任务开始 5.00 s，求解器读 5.00 到 6.50 s 的 16 点。首点 XY 为 (2.035734, 2.001009) m，XY 速度为 (0.017809, 0.001876) m/s，期望偏航速度 +0.113827 rad/s；末点 XY 为 (2.064124, 2.007251) m，XY 速度为 (0.019194, 0.006987) m/s。控制量还取决于这一拍的实测状态与上一次实际输入。操作步骤与 Gazebo 结果见 README §17.8。

#### 7.8.7 下一阶段的执行顺序

| 顺序 | 交付入口 | 完成检查 |
|---|---|---|
| B1 | `PlanarGrid` 接收人工 OccupancyGrid，固定地图原点、方向、分辨率，公布膨胀后的图 | 在空图、单柱、对角相邻占据格、完全封路上逐例核对通行判定 |
| B2 | 只读规划预览。用全图二维 A* 选通道，沿折线选局部目标。局部初始曲线遇障时，用同一搜索实现求碰撞段的引导，按 EGO 方法优化控制点，输出次数、完整节点时间及局部样条 | RViz 同屏看膨胀占据、全局折线、局部曲线；移动已知障碍后路线随图改变，封路时报告无解。逐段复核净空、始末导数、转速和速度上限 |
| B3 | 规划器异步返回版本化样条；参考层按节点向量采样，静态单柱交给相同 NMPC | 固定地图、起终点，比较几何净空与反馈艇身净空，分开记录规划耗时、控制超期与饱和 |
| C1 | 同任务的已生效/待生效时间表；地图更新后选择未来边界，校验位置、速度、加速度、航向边界和可停车前缀 | 人工延迟、乱序、旧版本、stop、地图二次变更后只接受适用轨迹；新旧窗口连续 |
| C2 | 可见 Gazebo 在同一时刻揭示同一静止柱，做刹停重规划和运动中接续对照 | 记录揭示到生效延迟、命令版本、最小实际净空及到达／制动结果；确定何时可转入声呐观测实验 |

#### 已知全局地图与局部障碍怎样协作（12-07 方案）

在 `rov_local_planner` 内增加 `global_grid_planner.h/.cpp`。拟议的 `GlobalGridPlanner::plan(grid,start,goal)` 返回世界系折线或无路原因，`selectLocalGoal(route,progress,lookahead)` 沿折线取前视目标。局部层的 `EgoPlanarPlanner::plan()` 管接续时刻的起始位置、速度、加速度，选时间和可执行的样条。全局折线只给方向与通道，局部平滑后仍逐段查图。两次 A* 可以复用邻居、代价与防穿角代码，区别在搜索的两个端点、范围和触发条件。

第一轮共用一张人工 XY 占据图，局部查询取当前艇前方窗口。下一轮固定先验图，在指定时刻叠加一处新占据；两者统一坐标、分辨率和地图版本后再膨胀一次。若障碍影响未执行轨迹，先检查能否在当前通道内局部绕行。若通道堵死或引导失去连通性，则把新占据纳入全局搜索，从当前可达位置重选通道，任务目标保留。局部与全局均失败时只执行仍有净空的制动段。每次记录目标、地图/轨迹版本、全局折线、新旧样条、真实艇位及净空。全图 A* 是本项目对已知地图任务的扩展；EGO 原仓的 `planGlobalTraj()` 生成多项式全局参考，优化器中的 A* 搜碰撞区段。[EGO 全局参考](https://github.com/ZJU-FAST-Lab/ego-planner/blob/bfda51284c8c1b476043255a8145ef925a3778a5/src/planner/plan_manage/src/planner_manager.cpp) · [EGO 区段搜索](https://github.com/ZJU-FAST-Lab/ego-planner/blob/bfda51284c8c1b476043255a8145ef925a3778a5/src/planner/bspline_opt/src/bspline_optimizer.cpp)

<a id="two-auv-platforms"></a>

### 7.9 四桨 ROV、Hippo 仿真与八桨 AUV 共用一套工程（2026-12-18 更新）

用户给出的第二平台采用 Pixhawk、八个推进器、DVL、深度计、GPS 和声呐。先按八桨主动推进设计，滑翔机提供已开发的 ESKF 数学核心。若第二平台也有浮力泵、移动质量块或推进/滑翔模式切换，再为这些执行器建立独立的动力学与任务模式。已取得[八桨 CAD 几何](#auv2-geometry)，推进器曲线和整艇实测参数待补。

#### 现有状态从哪里来

| 场景 | 已有输入、算法及输出 | 对迁移的影响 |
|---|---|---|
| Hippo S 弯仿真 | `hippo_nmpc.launch` 指定 `fake_state_estimation=true`。外部 `fake_state_estimator.cpp::OnOdometry()` 原样转发 `ground_truth/odometry → odometry`。本地 `StateAdapter::convert()` 校验帧与时间并将机体系线速度转为世界系。 | S 弯验证了跟踪控制。下一步用同一条真值作对照，给估计器单独喂有噪和延迟的观测。 |
| 实验室四桨 ROV 只读定位 | `FusionNode` 收 IMU、压力和 AprilTag 相机位姿。`HippoFusion::pushImu()/feedObservations()/updateReadiness()` 用 USTROV 的 `Ekf` 预测与更新，视觉和压力配对以建立高度基准。节点分发 `state/pose`、`state/velocity_body`、home 位姿与诊断。 | 当前 home 和 READY 对视觉有依赖。输出帧含 `vision_world`；接控制需正式发布同戳 Odometry、有效性和已定义的帧变换。实机融合尚未验收 READY/home，NMPC 目前仅接受仿真时钟。 |
| STM32 滑翔机 | `ug_estimation/core` 维护 NED 位置和速度、body→NED 四元数、陀螺与加计零偏。15 维误差状态，已有 IMU 预测、压力深度、倾斜和磁航向更新。早期 `226b3e9` 的 GPS、DVL 更新均为空。`464fc3f` 已有 GPS 水平位置与速度更新，`updateDvl()` 仍返回 false。 | 八桨在独立包内保留 `464fc3f` 纯数学副本，扩展 DVL 观测。滑翔机原仓和四桨估计链均不变。GPS 仍需单独核对原点、时刻和杆臂。 |

[仿真入口](../src/rov_bringup/launch/hippo_nmpc.launch) · [实艇融合](../src/rov_state_estimation/src/hippo_fusion.cpp) · [输出节点](../src/rov_state_estimation/src/fusion_node.cpp) · [状态适配](../src/rov_control_ros/src/state_adapter.cpp) · [滑翔机 ESKF（464fc3f）](https://github.com/Frrrrrrrrrank/Underwater-Glider/blob/464fc3fa1682ed2a43462c7204177346b509cbb6/software/Glider-App/estimation/ug_estimation/src/core/eskf.cpp#L260-L452)

<a id="auv2-pid"></a>

#### 八桨手柄开环、首个 PID 闭环与两个工作区（2026-12-25 更新）

**顺序。** 12 月 18 日已完成[离线适配、ESKF、物理推力分配与测试](../README.md#auv2-offline)，候选 DDS 表已通过生成核对。12 月 22 日用户确定优先打通手柄开环。八路回显已在 MEE 和 Jetson 分别通过本机回环测试。本轮在 MEE 上联调了笔记本客户端、模拟输入、遥测和逐桨执行软件。真实网线、手柄、飞控输出和 PID 仍待验证或开发。PID 是首个自动闭环，受控轴取决于实装推进能力与对应观测的质量。

<a id="auv2-manual"></a>

**地面站与手柄。** 手柄接操作者的笔记本。URGC 显示通过后台核实的艇型、两根摇杆原值、回中、使能、停止、链路状态和 Jetson 回显。操纵与遥测分别建连，不能用地址或手柄回显推断艇型。主页和手柄页共用同一次回显连接，见[后端分工和联调次序](#auv2-urgc-plan)。

| 用户指定的摇杆与功能 | 回显程序现行方向，实柄手感待核 | 按 FRD 图纸预计的逻辑桨组合，仅作离线核对 |
|---|---|---|
| 左上杆纵向，进退 | 前推为前进 | T1–T4 同向正推。轴线偏离筒心高度，会同时产生抬头力矩 |
| 左上杆横向，偏航 | 右推为艏向右转 | T1–T4 依次为负、正、负、正 |
| 右下杆纵向，俯仰 | 前推为艏下俯 | T5–T8 依次为负、负、正、正 |
| 右下杆横向，横滚 | 右推为右舷下沉 | T5–T8 依次为负、正、负、正 |
| RT、LT，升沉 | RT 上升，LT 下潜 | T5–T8 各加 `(RT−LT)/1000`，再和俯仰横滚一起限幅 |

这里的正负号来自[筒心几何矩阵](#auv2-geometry)。双杆各用 10% 死区，扳机按行程线性输入。横移不分配，开环没有定深和姿态保持。手柄百分比和牛顿推力之间的关系待标定。垂直桨横滚与俯仰力臂分别为 36 mm 和 277.5 mm，两轴灵敏度待实测。

**控制仓已有的回显协议。** [接收程序](../src/rov_auv2_manual/src/main.cpp)目前限定单客户端，默认仅本机 TCP 17882。网线测试分别用 `--bind`、`--peer` 指定艇端和笔记本的实际地址。来源过滤只用于隔离误接。艇端询问，站端按本轮序号应答，艇端再回显。以下为完整的三行示例，ASCII 空格分隔，逐行用 LF 结束，请求的应答最长 128 字节（含 LF）。不传额外的艇号或跨机时间戳。

```text
POLL/1 41
AUV2/1 41 sim idle 0 0 0 0
ECHO/1 41 ready 0 0 0 0 0 0 0 0
```

- 默认回显发 `AUV2/1 <序号> pad steer LX LY RX RY LT RT`。摇杆向右或向前为正，扳机从零到 1000。老式回显和模拟仍可用 `idle|hold` 四轴格式。停止和丢失报告四个零。来源在本次连接中固定。
- `ECHO/1` 返回序号、状态和 T1–T8 八个千分数。[decode、ManualGate 和 mix](../src/rov_auv2_manual/src/manual.cpp)校验来源、字段和范围。六轴回中为 `ready`，离开中位为 `active`。收到 `lost` 清零，`stop` 返回 `stopped` 并关闭连接。后续自动恢复只限普通回显。
- 联调周期约 50 ms，距上次合格响应达到 150 ms 清零并断开。只收到半帧不续期。超时 `timeout`、错误 `invalid` 或断开 `closed` 可能只在艇端日志出现，站端应标记回显不可用。仅在专用测试链路使用。协议不含标定、任务、执行权限和飞控写入。
- 单轴死区以外重新展开。T1–T4 与 T5–T8 组内各自等比限幅，左杆斜推不削减右杆幅度。输入 `1000 1000 0 -1000` 在已使能时应回显 `0 1000 0 1000 1000 1000 -1000 -1000`。八路只表示相对意图，不能推断力或 PWM。开环预览无须先取得 XY、深度或航向就绪。

**停止的两段验证。** 地面站请求上锁、手柄丢失、显式停止、断网、冻结或重放旧包时，Jetson 要独立撤销意图，停止优先于平滑限速。重新连接后须回中并重新取得操作权，禁止沿用旧指令。先在无输出测试中记录最后新鲜包、停止时刻和原因。远控超时由实测传输间隔与容许停止时间确定，不沿用自主任务的失联等待。另测 Jetson 到 Pixhawk 的指令停止而心跳仍在、整条链路中断两种情况。后续须在动力与执行器隔离下独立核实真实输出、中立与上锁保护，软件回显为零不能代替电调停转验证。

**先按现有入口认代码。** `Control_Sys_AUV` 是主仓。[USTROV](../../USTROV/README.md) 是 Git 子模块，含多个 ROS 2 包。`ROV_Control` 是自研工作区，按需调用 USTROV。Hippo 指这里用作参考的 HippoCampus 四桨艇型。USTROV 还含 BlueROV 配置，当前四桨手柄链[沿用 Hippo 的构型与推进器模型](../../USTROV/ustrov_ws/src/ustrov_control/README.md#L3-L37)。

| 场景 | USTROV 提供什么 | ROV_Control 做什么 |
|---|---|---|
| 实验室四桨手柄开环 | 手柄发推力和力矩，[Pi 端入口](../../USTROV/ustrov_ws/src/ustrov_bringup/launch/core.launch.py)启动 Agent、传感器桥、混控和执行桥。 | 手柄开环无需启动自研控制节点。 |
| 四桨实艇只读定位 | 传感器桥和 `ustrov_state_estimation` 的 EKF。 | [hippo_fusion.launch](../src/rov_bringup/launch/hippo_fusion.launch) 接入 `rov_localization` 的标签位姿，由 `rov_state_estimation` 中的 `HippoFusion` 处理融合与就绪判断。 |
| Hippo 四桨仿真 | [生成仿真艇](../../USTROV/ustrov_ws/src/ustrov_sim/launch/spawn_vehicle.launch.py)默认用 `hippo3`，提供 Gazebo 插件和真值转发。 | [hippo_nmpc.launch](../src/rov_bringup/launch/hippo_nmpc.launch) 调用仿真入口。自研的 `HippoDynamics`、`HippoAllocator` 和 NMPC 参数针对该仿真艇。实验室四桨仅仿照它搭建，两条实艇分别标定。 |

USTROV 的[角速度控制器](../../USTROV/ustrov_ws/src/ustrov_control/src/rate_control/rate_controller.cpp)已有三轴角速度 PID 和前馈。[PlanarTracker](../src/rov_control_core/src/tracking/planar_tracker.cpp) 是自研 Hippo 水平跟踪基线，使用 PD 和前馈，输出前向力与三轴力矩。两者保留，八桨另设自己的受控轴、限幅和增益。

**从观测到八路输出。** 表内自研路径相对 `ROV_Control/src`。已经实现的估计与分配分别验证，当前两者之间没有控制节点。

| 责任 | 位置和进度 | 输入和输出 |
|---|---|---|
| 采集与上行 | PX4 的驱动与 [DDS 附加表](../px4/auv2/msg/dds_topics.yaml)，`rov_auv2_estimation` 的 `px4_io.h` 与 `px4_sample_adapter.cpp` | 实包验证 IMU。按设备号选水压并监视空气选源，外置探头已有空气中实包，浸深待验。A50 先定义对底速度接口。 |
| 主估计 | [rov_auv2_estimation](../src/rov_auv2_estimation/) 中的 `EstimationSession` 和 `AuvEskf` | IMU 预测、压力深度和对底速度更新。`state/eskf/estimate` 单独报告姿态、深度、速度、XY 与绝对航向有效性。水面 GPS 另接。见[估计节点](#jetson-estimation-plan)。 |
| PID（待开发） | `rov_control_core` 新增 `auv_pid.h/.cpp`，`rov_control_ros` 新增 `auv_pid_node.h/.cpp` | ROS 节点核对目标、状态时效和所需观测。纯计算层按受控轴算出机体系三向力（N）和三轴力矩（N·m）的期望值。分配后用可实现值与期望值的差抑制积分累积。 |
| 八桨分配与标定 | [Auv2Allocator](../src/rov_control_core/src/tracking/auv2_allocator.cpp) 和 [八桨几何](../src/rov_bringup/config/auv2_thrusters.yaml)已离线验证 | 输入 FRD 合力与力矩，输出按 T1–T8 顺序的物理推力（N）、触界标记、可实现值和请求减可实现值。标定后再按逐桨曲线换成归一化命令，写入 [ActuatorControls.control](../../USTROV/ustrov_ws/src/ustrov_control_msgs/msg/ActuatorControls.msg)。 |
| 下行与接线（实物待核） | 开环已实现 [rov_auv2_output](../src/rov_auv2_output/)，没有复用四桨执行桥的默认状态接口和方向表。 | Jetson 把 T1–T8 的相对指令映射到 Motor1–8，Pixhawk 按输出功能和实际接线生成电调信号。 |

**换线示例。** 八桨程序按物理桨查 Motor。若 T3 对应 Motor6，则 `motor[2] = 6`，整张表为 1 到 8 的排列。再查 PX4 哪个端口分配到 Motor6。四桨 USTROV 的 `motor_input_indices` 查表方向相反，不直接复制。换端口只处理输出对应关系，移动桨位或改变安装轴向才需重算几何。符号仅补偿一次。示例不代表实艇接线。

**八桨 6C 实机通道（2026-12-22）。** 现场计划使用 [FMU PWM OUT（AUX）](https://docs.holybro.com/autopilot/pixhawk-6c/pixhawk-6c-ports)，推进器与[四桨实艇](../README.md#rov-pwm-history)同款、内置电调。用户确认八桨尚未接线。目标是桨号、信号端子、AUX 和 Motor 同号。设 k 为 1 至 8 的纸面桨号，桨 Tk 的正向力按几何表定义。建议 Jetson 数组下标 k−1 对应 Motor k，目标为 AUX k（6C 十针座第 k+1 脚），经独立端子 Sk 到该桨信号输入。1 脚舵机电源隔离，10 脚提供普通共地 PWM 的信号地。几何正方向与电调信号方向分开核验。上锁台架实际读到 `PWM_AUX_FUNC1` 至 `8` 全为 0，`PWM_MAIN_FUNC1` 至 `8` 依次为 101 至 108。当日八个 Motor 功能在 MAIN。12 月 25 日的迁移与线束核对见[隔离台架记录](../README.md#auv2-bench-settings)。新旧构建均支持 8 路普通 PWM。AUX1–4、5–6、7–8 分属 TIM0、TIM1、TIM2 参数组。本次导出三组都设为 400 Hz。AUX 当日上锁设定 1000 µs，MAIN 为 1500 µs。`PWM_MAIN_REV=252` 对应 MAIN 第 3–8 路反向，不能移作新接线方向依据。启用 AUX 前先核对上锁、失联和双向零输入的处理，避免在 MAIN、AUX 上重复分配。供货图的 PWM 脉宽 1–2 ms 未给出中立点、死区、频率或失信号行为。四桨曾使用的 1500 µs 是上锁配置。卖家的「±50 以内」缺少明确的起转判据，不写入混控或执行桥。先在动力与推进器信号隔离的条件下查波形，不把回显中的零直接当成停转脉宽。

**启动与验证。** `rov_bringup/launch/auv2_estimate.launch` 一条命令启动串口 Agent 和只读估计，用法见 [README §18.4](../README.md#auv2-live)。手柄开环之后，自动控制拟用 `auv2_pid.launch` 加载 `auv2_pid.yaml` 和 `auv2_thrusters.yaml`。首轮 PID 拟只记录计算结果，不发布执行指令。当前开环程序不请求模式和解锁，PX4 保留状态检查。每艇只允许一个节点发布逐桨命令。[四桨默认混控](../../USTROV/ustrov_ws/src/ustrov_control/config/actuator_mixer/ustrov_default.yaml)后四行全零，八桨分配启用时不启动该混控，也不套用包含它的整套四桨入口。

USTROV 的 `ustrov_underlay` 固定 `px4_msgs` 为 `392e831c`。八桨按飞控运行的提交选择独立的 `px4_msgs` 工作区。12 月 17 日的 1.18.0 `935addf1d6` 匹配 `df266a08`。12 月 22 日台架实读 `672f8660e0`，构建时间为 12 月 18 日 17:12:48，与前者的差异见下表。两版 `OffboardControlMode` 和 `ActuatorMotors` 字段相同。切换版本后仍须核对端点、发布者、QoS 和实收内容。旧桥和[单桨测试入口](../src/rov_bringup/launch/motor_probe.launch)默认使用 `vehicle_status_v1`，12 月 17 日板端实收 `vehicle_status_v4`。[单桨测试节点](../src/rov_control_ros/src/motor_probe_node.cpp#L46-L48)已支持下标 0 到 7，运行流程会[请求解锁](../src/rov_control_ros/src/motor_probe_node.cpp#L174)。只读采集和离线回放均不启动它或执行桥。

| 消息 | 12 月 17 日基线 | 12 月 18 日候选构建 | 对接影响 |
|---|---|---|---|
| `VehicleStatus` | `vehicle_status_v4` | `vehicle_status_v5` | `system_id` 从 uint8 改为 uint32。旧采集脚本还校验安装路径和消息版本。 |
| `SensorBaro` | 6 个字段 | 7 个字段 | [候选定义](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/msg/SensorBaro.msg#L6-L13)在设备号后增加 `is_external`。两版均无版本后缀，默认均未导出。 |
| `VehicleCommand` | `vehicle_command` | `vehicle_command_v1` | `target_system`、`source_system` 从 uint8 改为 uint32。 |
| `VehicleCommandAck` | `vehicle_command_ack_v1` | `vehicle_command_ack_v2` | `target_system` 从 uint8 改为 uint32。 |

**板端消息兼容性。** 已为 `672f8660e0` 单独构建 `px4_ws_672f8660e0`，并核对全部 273 个消息与 1 个服务。在同版接口内对七字段 `SensorBaro` 和 v5 `VehicleStatus` 做合成数据编解码。12 月 17 日静止包五路均可在原环境回读，新环境回读四路 16,636 条，跳过全部 119 条 v4 状态。12 月 23 日用这套 v5 消息在 Jetson 上成功解码 71 条实机状态、721 条七字段机内压力和 180 条空气数据。同日普通重启飞控后，联合测得外置 `5142033` 的 625 帧实机原始绝压。

**现场选择。** 按实际固件提交选择环境。不要将 v5 重映射成 v4，也不要跳过上锁状态和数据时效检查。12 月 17 日的 `collect_static.py` 只把 IMU 和姿态列为必需话题。发现 v5 而本机是 v4 时，版本检查会拒绝订阅。若完全没发现飞控状态，第 324 行的条件仍允许进入采集 `READY`。它也没有登记压力话题。新台架采集时须独立核对持续更新的上锁状态和外置压力，不能凭该提示开始操作。

#### Pixhawk 与 Jetson 的估计和控制分工（新艇）

**八桨主闭环（2026-12-17 澄清）。** Jetson 负责自研 ESKF、规划、控制。`rov_auv2_estimation` 先按源时间融合 IMU、外置压力和对底速度。A50 拟直连 Jetson，水面有效 GPS 后续接入。潜航期间用惯性传播和有效观测更新，锁底速度帮助约束速度和推算局部位置。航向需明确初始方向、允许的漂移和可用的独立航向观测。各任务按 Jetson 估计的有效性、时效和不确定度判断能否运行。规划与跟踪使用同一份经验证的状态。

Pixhawk 负责传感器采集和时间戳、执行器输出、上锁与失效保护。保留飞控 EKF2 运行，估计结果用于对照，并保留 PX4 对自身姿态等状态的检查。`xy_valid`、`v_xy_valid`、`heading_good_for_control` 描述飞控估计，不作为 Jetson ESKF 的就绪条件。水下无需为了这些标志把 A50 或自研估计回灌飞控。

<a id="auv2-pressure"></a>

**八桨水压路径（2026-12-23 更新）。** 用户确认新件已接在 6C 专用 I²C 口，核过针序，探头端经稳压取 3.3 V。商品图给出 0–30 bar 绝压、0.2 mbar 分辨率和 1.5–3.6 V 供电。用户确认型号为 [MS5837-30BA](https://www.te.com/en/product-CAT-BLPS0017.html)，实装 `672f8660e0` 包含匹配的驱动。建议沿用 Pixhawk 采样、TELEM2 传输、Jetson 解算深度的路径。四桨 [USTROV 传感器桥](../../USTROV/ustrov_ws/src/ustrov_core/src/px4_sensor_bridge.cpp#L153-L176) 把 `SensorBaro.pressure` 原值放到 `/uuv00/pressure`，未按设备号选源，也未转成米。旧 [HippoFusion](../src/rov_state_estimation/src/hippo_fusion.cpp#L105-L153) 依靠视觉配对建立高度基准。八桨直接保留原始设备号、采样时间、绝压、温度与错误计数，使用[固定参考气压 101300 Pa](#auv2-pressure-reference)。后续水面标定须由地面站显式发起。

1. **保留接入前基线。** 12 月 18 日接线前已在 QGC 读到 `V6C000002`、PX4 1.18.0 `935addf1d6`，`ms5837 status` 返回 `command not found`。当时唯一可见的 `sensor_baro` 设备 `4028193` 也是 `vehicle_air_data` 选用的空气气压源。无需重新拔线测基线。6C 对应的[默认构建](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/boards/px4/fmu-v6c/default.px4board)有 MS5611，[MS5837 默认关闭](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/src/drivers/barometer/ms5837/Kconfig)。区分“没有这个命令”“有命令但未启动”“已有外置实例”。[四桨的旧数据和量程疑点](../README.md#pressure-ms5837)不能代替新件核验。 12 月 22 日 16:57 台架确认运行 `672f8660e0`，查询返回 `Not running`，只见 `4028193`，当时尚未运行外置水压驱动。
2. **保留稳压供电。** [Holybro 的 6C 专用四针 I²C 口](https://docs.holybro.com/autopilot/pixhawk-6c/pixhawk-6c-ports)依针号为 +5 V、SCL、SDA、GND，信号 3.3 V。已读到的 [V6C000002](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/boards/px4/fmu-v6c/src/board_config.h#L146-L149) 为 Rev 2，板级定义为专用外部 I²C2，机内气压计在 I²C4。厂家接口表脚注另列包装序号末段 `20221100` 及此前批次的四针口接 I²C4。查其他实机时需核版本，不能根据 I²C4 的总线表分类推断专用口。MS5837 驱动使用 `0x76`，12 月 23 日在本艇 I²C2 实读设备号 `5142033`，与此前按位域推算的结果相符。本艇已核针序和稳压后探头供电，无需重插。断开 USB 和其他供电，确认完全断电再接插。
3. **识别外置实例。** 上锁、断开执行器和动力。确认驱动与型号匹配后，对照接入前后所有 `sensor_baro` 实例。核对 `vehicle_air_data.baro_device_id`，防止水压被[气压源选择逻辑](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/src/modules/sensors/vehicle_air_data/VehicleAirData.cpp#L152-L216)当作空气气压。空气源应保持 `4028193`。若选到了水压，先隔离来源，暂停浸深检查。12 月 18 日构建含 MS5837 驱动，默认启动脚本未启动它。12 月 22 日 17:42 定向启动未建立实例。该警告涵盖初始化期间的通信、PROM 校验等不同失败。12 月 23 日重新上电并刷入带 DDS 转发的固件后，同一启动命令成功。两次之间同时发生了供电和固件变化，首次失败的具体原因仍不明。首次启动外部驱动可能触发[校准参数保存](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/sensors/vehicle_air_data/VehicleAirData.cpp#L177-L202)和气压选源改变，应单列为有状态的台架操作。
4. **隔离空气气压选源。** 12 月 23 日首次试读前后，校准槽 1 保存外置设备号 `5142033`，优先级 75，高于槽 0 机内源的 50。`vehicle_air_data` 实际选中了外置源，停驱动后才恢复为 `4028193`。停机后外置末帧仍然可读，须同时检查设备号、外置标志、采样时刻和新鲜度。11:15 仅将本艇 `CAL_BARO1_PRIO` 改为 0，外压重开时 `sensors_status_baro` 显示新实例健康、禁用、优先级 0。运行期间 43 帧空气数据均选机内。未模拟机内传感器失效。按设备号查出实际校准槽位，不能拿实例号猜。外置槽位有效优先级为 0 时，[投票器](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/sensors/data_validator/DataValidatorGroup.cpp#L179-L218)排除其主用和故障回退资格，仍保留原始发布。小于 50 的正值仍可能被选中。即使为 0，[相对校准](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/sensors/vehicle_air_data/VehicleAirData.cpp#L400-L426)仍可能保存偏移。只读验收应对照原始压力和当时的空气气压源，不能用校正后的空气压力算水深。
5. **确认 DDS 实例。** 两版默认 DDS 表均无原始压力输出。v1.18 的[生成器](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/src/modules/uxrce_dds_client/generate_dds_topics.py#L136-L152)省略 `instance` 时使用实例 0，[候选版本](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/uxrce_dds_client/generate_dds_topics.py#L140-L156)规则相同。[附加表](../px4/auv2/msg/dds_topics.yaml)显式列出实例 0 和 1，对应 `/fmu/out/sensor_baro0`、`/fmu/out/sensor_baro1`，复查是否存在更多实例。在 Jetson 用候选构建的[原生成器](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/uxrce_dds_client/generate_dds_topics.py#L153-L179)做内存测试。原有 32 路生成头与构建产物逐字节一致，增加两路压力后为 34 路。同表列入 `/fmu/out/vehicle_air_data`，便于连续比对 `baro_device_id`。该测试生成 35 路和 36 个轮询槽，按当前枚举算出的 35 个对象号互异。重复写两个实例 0 会报错。省略一路的实例并将另一路写为 0 时，生成器通过，但两路都订阅实例 0，计算出的对象号同为 235。12 月 18 日 17:12 的构建仍为 32 路。新增表依赖 `672f8660e0` 的 `EXTERNAL_MODULES_LOCATION` 合并逻辑，指定 `ROV_Control/px4/auv2` 目录。旧提交不支持这套附加表机制。12 月 22 日 Jetson 在独立副本上完整编译同版 FMUv6C 固件并核对镜像。实得 35 路输出、36 个轮询槽，原 32 路和整张接收表保持一致。Flash 增加 496 字节，余 65,836 字节。启动脚本不变，原有链接及依赖警告仍在。12 月 23 日已安装在受检的 6C，实机 `ver all` 确认 `Dec 22 2026 17:13:13`，与 12 月 18 日同一提交的旧构建分开记录。Jetson 按本艇核准的外置设备号选取，启动顺序改变时重新识别。若来源未知、样本过期或设备号冲突，深度保持无效，不回退到机内气压。若复用传感器桥对照，可单独指定 `sensor_baro_topic`。只读核对不启动包含执行器桥的 `core.launch.py`。
6. **用已知浸深查单位和正负号。** [候选 MS5837 驱动](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/drivers/barometer/ms5837/MS5837.cpp#L292-L346)已按 30BA 型公式将结果乘 10 后以 Pa 发布。Jetson 不再乘 10。只让可浸水的密封探头接触静水，接口与电子设备保持干燥。以敏感面在水面附近的参考压为基准。深度增量为 `Δh = (p − p₀)/(ρg)`，`p` 和 `p₀` 是当前和基准压力（Pa），`ρ` 是水密度（kg/m³），`g` 为重力加速度（m/s²），`Δh` 单位 m、向下为正。取淡水约 1000 kg/m³ 和 9.81 m/s²，下移 10、20 cm 应比基准高约 981、1962 Pa，返回原位查回差。记录探头相对机体原点的偏移，ESKF 中按姿态补偿，A50 离底高度单独处理。

**校准槽和消息实例是两个编号。** 槽位按设备号保存优先级。uORB 实例在发布者启动时分配。本次定制固件的 [SensorBaro 队列长度为 4](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/msg/SensorBaro.msg#L15)，[多实例发布器析构](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/platforms/common/uORB/Publication.cpp#L48-L56)只在队列长度为 1 时自动注销。[分配器](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/platforms/common/uORB/uORBDeviceMaster.cpp#L134-L164)会跳过仍有发布标记的实例。12 月 23 日同一次开机内，外置 `5142033` 停止前在实例 1，重开后在实例 2，仍使用校准槽 1。旧实例保留了末帧。固件的[转发表](../px4/auv2/msg/dds_topics.yaml)和 Jetson 的[订阅](../src/rov_auv2_estimation/src/auv_estimation_node.cpp#L59-L64)、[回放](../src/rov_auv2_estimation/src/recording.cpp#L121-L123)、[适配器](../src/rov_auv2_estimation/src/px4_sample_adapter.cpp#L287)目前只支持实例 0、1。单独增加一条固件转发项仍不足以处理反复启停。当前台架做法为每次飞控开机仅成功启动外置一次，联测期间保持运行，重连 Jetson 不重启驱动。核对外置标志、设备号、样本新鲜度和持续更新，避免使用旧实例。

<a id="auv2-autostart"></a>

**上电自启动（2026-12-23 已实测）。** 不重刷固件，也不手敲命令。实装提交的 [rcS](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/ROMFS/px4fmu_common/init.d/rcS#L419-L429) 先启动板载传感器，再由 [rc.serial](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/ROMFS/px4fmu_common/init.d/rcS#L614-L618) 按参数启动串口服务，最后执行 [SD 卡 `etc/extras.txt`](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/ROMFS/px4fmu_common/init.d/rcS#L717-L723)。`UXRCE_DDS_CFG=102` 让客户端在 TELEM2 自启，`extras.txt` 中的 `ms5837 -X -b 2 start` 随后启动探头。本艇[三次断电](../README.md#auv2-live)均恢复机内 `4028193` 在实例 0、外置 `5142033` 在实例 1，采样时刻递增，空气源保持机内且 DDS 连通。源码不保证实例号，探头初始化失败也不会自动重试。换板需重新核对。

**串口负载估计。** 生成器未设限频时使用 4 ms 的默认轮询间隔，实际数据率取决于发布端和链路。若两路原始压力各按 20 Hz、空气选源按 5 Hz 估算，新增 uCDR 负载为 `2 × 36 × 20 + 41 × 5 = 1645 B/s`。36 和 41 分别是两种消息每条的负载字节数。20 Hz 和 5 Hz 是本次实装固件的配置上限，只有驱动和 DDS 客户端运行时才有相应样本。12 月 23 日仅机内压力源在线时，按首末源采样时刻和样本间隔数计算，原始压力约 20.00 Hz、空气选源约 5.00 Hz。首段没有录 IMU 和外压样本。另一次软件重启后先启动探头、再接通串口，31.202 s 包内两路原始压力均有 625 帧，机内约 20.00 Hz、外置约 19.99 Hz，空气选源 156 帧均为机内。对时收敛后客户端读到 Payload tx 39,184 B/s、rx 0 B/s。外压采样到发布最长 9.466 ms，采样至 Jetson 录入最长 86.69 ms，含对时误差。该包未录 IMU，不能据此判断 IMU 覆盖。12 月 17 日旧版飞控曾显示 Payload tx 为 34,123 B/s，是一次瞬时读数。实际还要考虑 XRCE 分帧和串口开销，按新版本实测 IMU 采样覆盖、压力样本年龄和传输计数，再决定限频。

12 月 17 日飞控对应的 [PX4 v1.18.0 默认 DDS 表](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/src/modules/uxrce_dds_client/dds_topics.yaml)包含 `sensor_combined` 和 `actuator_motors`，未列 `sensor_baro` 与 `sensor_mag` 输出。水压或磁场观测若由飞控转发，须另核实设备、驱动和导出接口。四桨旧固件的压力话题不能直接沿用。

**逐桨输出建议，尚未在八桨实测。** Jetson 先将期望合力和力矩分配到八桨，再按标定换成无量纲逐桨指令，采用 `direct_actuator` 和 [`ActuatorMotors`](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/msg/versioned/ActuatorMotors.msg#L3-L16)。[该分支](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/src/modules/commander/ModeUtil/setpoint_types.cpp#L44-L56)不启用 PX4 运动控制器和控制分配器。Pixhawk 按通道功能与输出配置产生电调信号。选 PWM 时脉宽由板端生成。应联合核对消息的 `reversible_flags`、[输出转换](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/src/lib/mixer_module/functions/FunctionMotors.hpp#L81-L122)、电调正反转、实测中立点与上锁值，避免重复补偿推力曲线。

**执行许可单独验证。** PX4 v1.18.0 的[控制层检查](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/src/modules/commander/HealthAndArmingChecks/checks/offboardCheck.cpp#L47-L104)对逐桨直控没有附加本地位置或速度要求。[Offboard 通用条件](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/src/modules/commander/ModeUtil/mode_requirements.cpp#L162-L165)仍包括角速度、姿态和外部控制信号，[姿态检查](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/src/modules/commander/HealthAndArmingChecks/checks/estimatorCheck.cpp#L825-L851)核对时间和四元数。另核实机预检和输出许可。在推进器与动力物理断开的独立验证中，分别检查逐桨命令停更但心跳仍在、整条通信中断时的飞控模式和实际波形，确认符合约定的安全输出。

<a id="jetson-estimation-plan"></a>

#### Jetson 的实现位置、输入时刻和验收顺序（2026-12-18 更新）

**现行入口。** 八桨单独放在 [rov_auv2_estimation](../src/rov_auv2_estimation/) 包内。原 [rov_state_estimation](../src/rov_state_estimation/CMakeLists.txt) 在配置时查找四桨上游 EKF，并给 `rov_hippo_fusion` 加载 Eigen 插件。拆包后，八桨在没有 USTROV 的环境中可单独构建。启动配置和只读运行步骤见 [README §18](../README.md#auv2-offline)。以下为已实现的数据流。

| 入口与实现 | 调用和边界 |
|---|---|
| [实时订阅](../src/rov_auv2_estimation/src/auv_estimation_node.cpp) 与 [MCAP 回放](../src/rov_auv2_estimation/src/recording.cpp) | 共用 [px4_io.h](../src/rov_auv2_estimation/include/rov_auv2_estimation/px4_io.h) 的字段映射、[配置](../src/rov_bringup/config/auv2_estimation.yaml)和 [EstimationSession](../src/rov_auv2_estimation/src/session.cpp)。实时时钟取 ROS 接收时间，回放取录包接收时间。状态话题使用编译时 v4 或 v5，压力字段数必须匹配。回放先查 RIHS 摘要。节点定期核对发布者数量、类型和可得的摘要，未公布摘要的 XRCE 端点仍依赖事前版本核对。 |
| 上锁与时钟 | `onStatus()` 将上锁、解锁和状态未知分开。初次对齐及重对齐需要上锁。对齐后允许持续估计。接收时钟回退、发布者冲突或严重 IMU 断流清空历史，固定参考气压保留。同一段断流只记一次。台架录包仍单独验收全程上锁。 |
| [Px4SampleAdapter](../src/rov_auv2_estimation/src/px4_sample_adapter.cpp) | `decodeImu()` 检查两种积分窗口、覆盖缺口、削顶与校准变更。将加计比力插值到陀螺积分中点，缺右端点时等待，不外推。校正已由 DDS 完成，直接取整数微秒并先作差。`decodeDvl()` 将锁底速度和 3×3 协方差从传感器坐标转到 FRD。输入 [BottomTrack](../src/rov_auv2_estimation/msg/BottomTrack.msg) 使用采样时刻和 `dvl_sensor` 坐标，A50 原始数据解码及板端对时待实测。 |
| [AuvEskf](../src/rov_auv2_estimation/src/auv_eskf.cpp) | `align()` 在静止窗口以比力定倾角、陀螺均值定零偏，航向取显式初值。单一静止姿态只校正比力模长误差，不能区分横向加计零偏和倾角。`onImu()` 传播 15 维误差状态。`onDepth()/onDvl()` 按源时刻入队，`advance()` 在观测时刻切开 IMU 积分，同戳先水压、后速度。迟到时从严格早于观测的快照重放后续 IMU 和已收观测。默认历史 300 ms，帧数上限 2048，传感器还各自受新鲜度限制。 |
| [状态输出](../src/rov_auv2_estimation/msg/AuvEstimate.msg) | 每 20 ms 发布 `state/eskf/estimate`，采用估计时刻和局部 Z 向下坐标系。速度与角速度为机体 FRD 分量，深度、垂向速度向下为正。没有水平锚点和独立航向观测时，XY 与绝对航向均无效。先保留分项有效位，后续再提供完整位姿、FLU 速度和协方差的里程计接口。 |

**水压的取舍。** `observeAir()` 检查 `vehicle_air_data.baro_device_id` 是否持续为已确认的机内设备。`decodePressure()` 只取配置的外压设备，新版还核对外置标志。候选驱动发布前已将采样时刻回推 8,860 µs，适配层只检查采样至发布时间差，不再扣除转换时间。空气数据采样时刻为该实例最近一组样本的平均，不要求两路时间戳相同。保留各实例最后一帧的设备、温度、绝压、错误计数变化、源时间、接收时间和判定原因。实例与目标设备冲突、计数器回退、空气源丢失或切换后，撤销对应深度有效性，保留固定基准。飞控空气源数据超过 0.6 s 未更新也要撤销深度，空气压数值不参与换算。

**版本差异。** 12 月 18 日归档包使用 `confirmSurface()` 和 20 帧临时水面窗口。12 月 22 日工作树已移除该采集流程、`confirm_surface` 服务和 `--surface-at-us` 参数。`surface_pa` 返回 101300 Pa，旧采样窗口的两个时间字段保留为 0。按 `depth_valid` 判断融合深度是否合法。

<a id="auv2-imu-gaps"></a>

**IMU 单帧近似（2026-12-24，对齐后启用，实包验证限上锁低动态）。** 目标是减少孤立缺口引起的数秒失效。以下数值见[默认配置](../src/rov_bringup/config/auv2_estimation.yaml)。

1. `loadConfig()` 读入参考周期 4500 μs，缺该字段或设为 0 则关闭近似。`classifyCoverage()` 要求两路结束时刻和积分中点各自递增，间隔不超过 20 ms。覆盖差为相邻结束时刻之差减本帧积分时长。陀螺和加计的绝对差分别不超过 500、3500 μs 时按实测处理，包括完整的 9 ms 积分。
2. 单帧候选要求陀螺覆盖差、前后两帧陀螺积分时长都在 4000–5000 μs，加计覆盖差大于 3500 μs 且与陀螺相差不超过 3500 μs。超容差重叠、仅一路缺测和连续多帧缺失都中断。
3. [会话](../src/rov_auv2_estimation/src/session.cpp)的 `onImu()` 只在已对齐且不在恢复期时接受候选。加计仍等真实右端点。`predictTo()` 用缺口后实测帧均值近似这一步，按源时刻推进，不造帧。`noteShortGap()` 每个原始缺口计一次，迟到压力重放不重复计数。
4. `imuDegraded()` 用缺口后首帧源时间起算，接纳的源时间走满 2 s 后恢复。对齐前缺帧、恢复期再缺或超限均重置。`observeTime()` 发现 IMU 超过 150 ms 未更新时调用 `interruptImu()`，同一段静默只记一次。上锁状态过期将撤销初始化和弱纠偏许可，已运行的传播继续。
5. 节点 `publish()` 和回放 `report()` 分列近似、降级与中断。[第 4 步](../README.md#auv2-live)分开验收启动和运行，末帧恢复不抹去运行中失效。订阅端需重编译。

另核[时效拒收与时钟偏移](../README.md#auv2-clock-check)。500 µs 限制的是相邻积分的覆盖差，不能处理源时刻超前。

<a id="auv2-pressure-reference"></a>

**12 月 22 日已实现固定气压。** 首次使用本艇经确认的外置绝压计时，参考 [Blue Robotics MS5837 官方库的 depth()](https://github.com/bluerobotics/BlueRobotics_MS5837_Library/blob/master/src/MS5837.cpp#L207-L213)，用固定参考气压 101300 Pa。每个有效样本由 `depthAtSample()` 计算感压面深度 `h = (p − p_ref)/(ρg)`。其中 `p` 是外置绝压，`p_ref` 是有效参考气压，单位均为 Pa。淡水沿用项目的密度 `ρ = 1000 kg/m³`、重力加速度 `g = 9.81 m/s²`，`h` 以 m 计、向下为正。保留带符号读数。气压相差 100 Pa 会产生约 1.02 cm 的偏移。首次接入的浸深验收看压差，不凭空气中的深度是否显示零判断。外压未选源时保持 `water_id=0`。适配器检查绝压在 70,000–3,000,000 Pa 内，防止把数量级明显错误的数据送入滤波。A50 离底高度和内置气压不作深度输入。

**地面站待加「压力标定」。** 只有操作者确认探头在水面气压环境中，在地面站对所选艇显式发出新指令，Jetson 才开始一次标定。启动、重连、重对齐、压力恢复和 IMU 中断都不触发。建议沿用上锁台架条件。地面站显示参考气压及来源、探头标识、样本进度、标定时间和成功或失败原因。收到指令只表示开始，保存成功才回报完成。

**12 月 23 日离线检查。** 在空气中，首个具备上锁与机内选源信息的 10 帧窗口到达跨度 0.458 s，极差 160 Pa。按同一起点再分 62 个互不重叠的整组（含首组），极差最小 90 Pa，中位数 190 Pa，最大 340 Pa，无一满足原定 80 Pa。2 s 内采 10 帧在本包可行，80 Pa 极差条件需在静置复测后重审。以下仍为拟议规则，本次没有执行标定或修改阈值。

1. 从 Jetson 接受指令开始，2 s 内收到同一外置源的 10 个连续新样本。按采样时间排除旧帧与重复帧，各帧为 70–120 kPa，极差不超过 80 Pa。换源、错误计数异常、通信中断、超时或不稳均终止本次，须再发新指令。不能滑动寻找下一组稳定数据。
2. 先测外置源真实采样间隔，再定标定专用的断流阈值。12 月 18 日旧版 `max_age_us = 150000` 同时限制采样间隔，若为 5 Hz，正常间隔 200 ms 就会失败。10 帧在 5 Hz 下首尾相距 1.8 s，还要计入等待首帧和传输耗时。当前版只核验到达时的样本年龄。外压实际频率尚未测量，未来标定窗口须独立于控制时效。
3. 合格后取 10 帧均值，建议按艇和探头记录在 Jetson，原子保存成功后替换当前 `p_ref`，直至下一次显式标定成功。掉电、重启、断连、失败和取消都保留原基准。首次未标定才用 101300 Pa，已保存记录损坏应告警。测量失效时撤销当前深度有效位，保留基准。设备号不一定能区分同口同型号替换件，换件需确认身份。重复指令不重复采集。
4. 单独验证水下重启。当前 ESKF 静止对齐将位置初始化为零，在较深处首次压力创新可能超门限。建议以可信压力和当前姿态补偿探头杆臂后初始化垂向位置，并防止同一帧重复融合。用水面、已知非零深度、断流恢复与失败标定回放检查。不可通过关闭异常值检查解决。解锁后连续估计已做软件测试。动态重启和自动定深另行设计与验收。

**数学副本和 DVL。** `vendor/ug_estimation` 来自滑翔机 `464fc3fa1682ed2a43462c7204177346b509cbb6` 的 `software/Glider-App/estimation/ug_estimation`，仅取核心头与 `eskf.cpp`。主仓固定副本以解除跨仓构建依赖。副本调整 `updateDvl` 声明、移出空实现，并加 `prepareDepthRecovery()` 按外压源时长启用核心既有恢复逻辑。本批给 AUV2 副本的 `updateDepth()` 增加仅垂向更新选项，使用修正后的增益计算状态与 Joseph 协方差。合并上游时复核上述差异。[新增观测](../src/rov_auv2_estimation/src/dvl_update.cpp)以机体系原点速度加角速度叉乘杆臂预测测点速度，在右乘姿态误差下同时保留姿态和陀螺零偏偏导。用新息检验和 Joseph 形式更新协方差。失锁清除速度有效位，同戳冲突优先失锁。默认连续三帧锁底且通过更新后才恢复。测试覆盖纯转动、15 列雅可比差分、延迟重放和失锁恢复。未接入磁航向或水面 GPS，不能从纯惯性位置积分推断定位就绪。

**后续控制接口。** 当前 [StateAdapter::convert()](../src/rov_control_ros/src/state_adapter.cpp#L33-L44) 要求位置和速度均有限。八桨 PID 应按实际控制的轴读取带有效位的同步状态，所需量失效、重置或模式退出时撤销相应控制并重置积分。水平位置无效时不补零。

**跨机合成样本。** MEE 按 `672f8660e0` 的生成头 `uORB/ucdr/sensor_baro.h` 构造 8 条字节串，Jetson 只收到字节串。七字段均读回，重编码差异只出现在对齐填充。最后一条将源采样时刻设为 0，发布时刻设为 127 s。序列化规则给两者加相同的同步偏移后，采样戳虽非零，仍比发布戳早 127 s。因此 `decodePressure()` 须同时核查采样至发布间隔、已对时的样本年龄和时间顺序。时间基准未确定时不以接收时间替代采样时间。这次跨机验证限于消息布局和压差算术。后续 MEE 已另外在完整适配链中覆盖该时差反例。

USTROV 是固定的外部子模块，原 Hippo 的 `sensors_readonly.launch` 仍可复用其传感器桥做观测对照。当前桥的 `Px4StampToRos()` 用首条非零输入的“本机收到时刻 − 输入戳”估计偏移；`OnSensorCombined()` 对角速度和加速度写同一戳。首帧在途时间会混入偏移，桥后 stamp 与到达时刻的差值只能反映部分变化。新艇直接订阅同一个 Agent 提供的原始 `px4_msgs`，保留加计相对陀螺的时差。12 月 17 日的 PX4 v1.18.0 实包已应用 DDS 同步偏移，避免二次对时。滑翔机核心的 `predictImu(t, gyro, accel)` 只收一个时刻，当前先按各自积分中点对齐，再用录包核对采样覆盖。DVL 若提供以太网和测量时刻，则优先接 Jetson，并单独对齐其时钟。延迟统计采用同一时间基准，Jetson 内各处理步骤用单调钟计时。[上游桥](../../USTROV/ustrov_ws/src/ustrov_core/src/px4_sensor_bridge.cpp) · [板端 DDS 时间戳转换](https://github.com/PX4/PX4-Autopilot/blob/935addf1d6bec6e955b155494a52e7eb4b750eb3/Tools/msg/templates/ucdr/msg.h.em#L138-L144)

后续只读录两组（空闲、与首版 PID 同等计算负载），记录源采样、Jetson 回调、最后传播到的 IMU 时刻、状态发布及控制消费。分别算到达延迟、控制读到的状态年龄、各观测年龄、最大 IMU 缺口与 P50/P95/P99；用同一份数据比较按时间到达和按源时刻更新时的速度、航向及位置误差。现有 Hippo 仿真状态年龄上限 20 ms、到执行时刻的预测上限 120 ms、控制周期 100 ms；仅作初始参照。固定延时可按采样时刻处理，观测迟到、长尾丢帧和未观测区间仍需在控制预算内验证。

<a id="auv2-depth-tilt"></a>

#### 上锁对齐、持续估计、深度恢复和倾角校正（2026-12-24）

**什么时候可以动。** [EstimationSession](../src/rov_auv2_estimation/src/session.cpp) 第一次对齐要求新鲜上锁状态及至少 5 s、300 个合格的静稳样本。之后解锁或状态过期不会清空估计。迟到的解锁报告若落在初始化时间段内，则该段零偏不可信，必须重新对齐。源冲突、真实时钟回退或超出 IMU 恢复范围仍清空估计，解锁期间不自动学习新的零偏。录包检查将上锁要求和估计连续性分别报告为 `lock_lost` 和 `continuity_lost`。

**深度恢复。** 实时节点和 MCAP 回放共用以下路径。没有新外压时不能靠定时器自动恢复。

1. `onPressure()` 先核对外压设备、实例、空气源、新鲜度、量纲和错误计数。通过后用固定参考气压换算探头深度，把最近一次外压故障边界带入 `DepthSample`。机内气压不参与水深换算。
2. [AuvEskf::applyDepth()](../src/rov_auv2_estimation/src/auv_eskf.cpp) 在探头采样时刻调用 `updateDepth()`。从本段首次被新息门限拒绝的样本开始计时。正常接受、外压或选源故障、相邻采样间隔超过 `pressure.timeout_us`（250 ms），或相邻压力读数互相矛盾，都会打断连续拒收。重复帧不推进时钟。两次感压面深度允许的差值为 `pressure.recovery_margin_m`（固定余量 0.15 m）加上 `pressure.recovery_speed_m_s`（速度上限 3 m/s）乘本次源时间间隔（秒）。按 20 Hz 和 10 Hz 采样时，允许差分别为 0.30 m 和 0.45 m。两个值都是台架初值，只影响恢复计时。
3. 拒收满 `pressure.recovery_us`（默认 1 s，0 关闭），且本帧仍被新息门限拒绝时，沿用数学核心的恢复公式。20 Hz 等间隔下要到第 21 个拒收样本。按当时姿态扣除探头杆臂，重设垂向位置，垂向速度置零，解除这两维的交叉协方差并恢复初始方差。保留姿态、偏置和固定的 101300 Pa。正常观测恰在门限时到达则优先正常融合。
4. 恢复帧增加 `depth_rejected` 和 `depth_reset_count`，不增加整机 `reset_count`。须再有合格样本正常融合才恢复 `depth_valid`。连续性验收仍记这段失效。持续偏离真值但通过设备和量程检查的压力也可能被采用，恢复计数不表示传感器已校准。正常更新仍走原有新息门限。长时间拒收后，预测方差增大，错读也可能通过正常更新。定深控制接入前，须核验压力质量，并在深度重置时暂停定深、保留告警、明确积分状态如何处理。

**无有效 DVL 时的水压修正。** 观测时刻尚未锁底、对底速度已超时或同刻报告失锁时，只保留卡尔曼增益中向下位置与速度两行。状态和 Joseph 协方差更新使用同一份增益。完整的杆臂预测、创新门限和拒收恢复保留，避免水压变化把俯仰拉偏。有新鲜且已经融合的对底速度时保留原全量更新。此改动仅在控制仓的数学副本中。迟到压力按历史速度的有效性处理。

**倾角校正。** [updateTilt()](../src/rov_auv2_estimation/src/auv_eskf.cpp) 先扣加计零偏，再比较测得比力与陀螺预测的向上方向。普通校正要求角速率低于 0.05 rad/s、模长与重力之差小于 0.50 m/s²、同向且垂直于预测方向的分量小于 0.30 m/s²。持续 200 ms 后最多按 20 Hz 校正。比力模长接近重力仍可能在前进加速。方向不符累计连续 3 s 时标记 `tilt_degraded`，保持 IMU 传播。

**弱纠偏。** 只有当前连续上锁、三轴读数稳定达 3 s、扣除零偏后的角速率和比力模长满足更严的静止检查、横向分量小于 0.60 m/s² 且无短缺口降级时，才用四倍观测方差尝试纠偏。仍检查创新门限。记录 `tilt_weak_updates`，回到普通范围且成功一次常规校正后才清除降级。解锁、状态未知或明显运动中断弱纠偏计时。每个 IMU 历史步保存当时的上锁段起点，避免迟到压力重放时误用后来的上锁状态。静止判断仍是假设，拖动艇体或缆绳持续拉力可能造成误判。

**配置和重放。** [YAML](../src/rov_bringup/config/auv2_estimation.yaml) 默认开启两项。旧文件缺少 `pressure.recovery_us` 或 `tilt` 时各自关闭。已配置恢复时，缺少相邻读数检查参数则沿用上述试验初值。压力拒收起点、上一帧压力的时刻与深度、近静止起点和上次倾角更新时刻随滤波状态一起保存。迟到观测从历史快照重算，不能按接收次数重复计数。解锁或未知状态迟到时，`revokeDisarmedFrom()` 按源时刻撤回缓存内相应的上锁许可，`replayFrom()` 重放 IMU 和后续观测。默认只可回查 300 ms，不能撤回已经发出的旧报告。乱序旧外压计作拒收，不覆盖最近读数及其时间和错误计数。见 [§18.4 的试验和使用条件](../README.md#auv2-live)。

<a id="auv2-urgc-plan"></a>

#### Windows 手柄、URGC、Jetson 和八桨输出（2026-12-25 本机模拟联调）

**连接方式。** 笔记本主动连接 Jetson。有线网卡使用同一子网的不同地址。手柄插笔记本，URGC 后台负责采样和 TCP。网页读取本机后台状态，并可确认连接和退出动力，不下发杆量。Jetson 的 ROS 2 走本机共享内存，Micro XRCE-DDS Agent 经 TELEM2 连 Pixhawk。笔记本无需安装 ROS 2。[构建和启动见 README §18.6](../README.md#auv2-wired)。

| Jetson 服务 | 数据方向和权限 | 实现 |
|---|---|---|
| TCP 8810 | 只读遥测。仅允许指定对端和一个连接，收到客户端数据就断开 | [bridge_node.cpp](../src/rov_auv2_gateway/src/bridge_node.cpp) |
| TCP 17882 | 双杆与扳机和八路意图。只允许回显，支持模拟和真实手柄 | [manual.cpp](../src/rov_auv2_manual/src/manual.cpp) |
| TCP 17883 | 独立的空跑或执行进程，普通 TCP。只接受 `peer` 指定的笔记本地址，艇号、启动标识和模式一致才能接管 | [operator_server.cpp](../src/rov_auv2_output/src/operator_server.cpp) |

**艇况和设备身份。** [Summary](../src/rov_auv2_gateway/src/telemetry.cpp) 的 `onEstimate()` 订阅 `/auv2/state/eskf/estimate`。`updateSample()` 按源时刻判定年龄，相同采样时间不续期。失效立即撤值。发布者冲突或时钟回退清全组。仅估计器重置时清姿态、深度和压力，保留仍然新鲜的锁态和计数。深度单独恢复时只撤深度。`buildTelemetry()` 与 `publishFrame()` 每 50 ms 发一行 UTF-8 JSON。半帧必须发完或断开，不把后续帧拼进半帧。拥塞超过 150 ms 时断开。

帧头为 `v=1`、`vehicle_type=auv2`、`vehicle_id`、Linux `boot_id`、递增的 `seq`、`origin` 和能力清单。每一组带 `sample_us`、`age_ms`、`ttl_ms=250`、`valid`、`reason` 和 `data`。用各自主机的单调时钟累计本地等待时间，不直接相减两台机器的墙钟。

- `auv_estimator` 用发布时刻 `report_us`，独立报告状态是否新鲜。未收到可信飞控状态时 `disarmed=null`。列出 IMU 中断、降级、倾角冲突和重置计数。
- `auv_attitude` 用 IMU 源时刻。四元数按 FRD 转成角度。横滚、俯仰可以独立显示。没有绝对航向时 `yaw_deg=null`。
- `auv_depth` 为向下为正的估计深度和垂速，使用最近一次接受的外压时刻。没有可信水平位置时不画轨迹。
- `auv_pressure` 只取符合设备号和选源检查的外压，单列原始 Pa、固定参考 Pa 和错误计数。内置空气源不能充当外压。

**站端怎样接收。** 同级的 `Underwater-Glider/station` 中，`groundstation/app.py` 在启动时选择一个艇型。AUV2 模式隔离 H7 订阅和控制服务。`auv2_link.py` 核对身份、启动标识、来源、序号和样本结构，调用 `StateStore.publish_auv2()` 一次替换四组样本。每次连接分配新的设备会话号。遥测和普通手柄回显可以自动重连。动力会话结束后必须人工重开。旧回显不能挂到新会话。

**网页和输入。** 双击笔记本的 `URGC-AUV2.cmd`，`GamepadService.poll_once()` 读固定槽位。双杆各轴范围为 −1000 到 1000，LT 和 RT 各为 0 到 1000。两扳机分别检查归零。短按 X、丢失手柄和双肩保持中断由采样事件计数保留。样本达到 100 ms 拒收。网页从本机采样画手柄，八台推进器只画艇端对同一序号返回的混控量。

1. `Auv2Link._receive()` 确认艇号、启动标识和新鲜艇况，自动启动 17882 六轴回显。`sim` 保留人工重连，不能切入动力。
2. 两个按钮共用 `togglePower()`。点「连接动力」并确认后，本机同源网页通过 `/api/v1/auv2/power` 只提交本次艇况号和回显编号。后台 `connect_power()` 复查艇况会话、手柄和回中，结束旧回显。禁止网页选择端口、下发轴值、解锁或在刷新后主动恢复动力。解锁后，发起页可在同一条 WebSocket 上发送 `limit N`，后台 `power_session()` 交给 `ManualClient.set_limit()`，随下一帧送到艇端。页面显示的限幅取自艇端回执。
3. `ManualClient._run()` 在握手前后复核艇况、双杆、肩键和扳机。连上 17883 后先核对艇端发来的 `BOAT/3 <艇号> <boot_id> dry|live`，本轮只发一次 `TAKE/3 <新操纵号>`。艇号、启动标识、模式不符则结束。发起页的 `keepPowerOnSnapshot()` 仅在收到同一艇况、同一轮操纵的有效推送后续期，两次至少相隔 500 ms。切换标签不退出，计时器不发送保活。有效推送间隔达到 1 s 就请求退出，页面完全挂起时还有后台的 2 s 超时。关页、断流和会话变化都不能自动恢复。艇端另有 150 ms 输入检查。
4. `ManualClient._exchange()` 每次只响应一个 `POLL/3 <序号>`，应答为 `AUV2/3 <序号> pad <动作> LX LY RX RY LT RT <限幅>`。末项为 0 表示不改，1–100 为操作者新设的百分比，只随一帧发送，没被采用也不补发。动作有 `steer`、`shoulder`、`both`、`disarm`、`lost`、`stop`。艇端拒收模拟来源、旧版本、重复序号和缺失扳机。
5. `ECHO/3` 返回序号、混控状态和八个千分数，随后附 `enabled|blocked`、原因、最近已提交给 ROS 的输入序号、`none|zero|drive`、实际锁态、双肩计时毫秒数和当前限幅。空跑为 `0 none`。回执超龄 150 ms 时撤下显示。已发布序号小于当前询问序号，仍需独立测量引脚和电调。

**解锁与停机。** [OperatorServer](../src/rov_auv2_output/src/operator_server.cpp) 同时只接一个操作者。[OutputGate](../src/rov_auv2_output/src/output_gate.cpp) 的输入、飞控状态、ACK 和定时器由 [OutputNode](../src/rov_auv2_output/src/output_node.cpp) 串行处理。输出与估计是否对齐分开判断。

- 开机只等待。接管后，确认新鲜上锁、无保护、双肩与扳机松开且双杆回中，才以 20 ms 周期预送 `direct_actuator` 心跳和八路零量。计时取 Jetson 单调时钟。每帧都要保持双肩同时按住、杆量回中且扳机为零，满 2 s 且已预送至少 1.1 s，才可请求切换 Offboard。已在该模式时可直接请求解锁。
- `queue()` 排队，`tick()` 取出，`sendRequest()` 通过 `vehicle_command_v1` 发送。`onAck()` 匹配 `vehicle_command_ack_v2` 的命令号、系统、组件和时间，`onStatus()` 读取 `vehicle_status_v5`。切模式与解锁各限一次普通请求。`confirm()` 需在 2 s 内收到接受回执及命令后的对应状态，次序不限。拒绝或超时即终止。
- 解锁确认后，先松开双肩，双杆回中，扳机归零。之后正常操纵无需按住 LB。按肩键会撤销非零量，必须再次松开并回中。混控按水平组、垂直组分别等比限幅。[MEE 执行参数表](../src/rov_bringup/config/auv2_output.yaml)随 Git 同步。`toMotors()` 按物理桨序把八路归一化请求分别乘 `sign` 和当前限幅，写入 `motor` 指定的八个槽位。限幅由八桨共用，接管时取参数表的 `limit_percent`。`OutputGate::update()` 只在本次连接已解锁时采用新值，下一拍（20 ms）起生效，上锁后保留，断开后恢复默认。T2、T4、T6、T7 在这里单次取反，页面回显仍按 CAD 正推力显示。双向掩码为 255，余下槽位填 NaN。
- X 优先清零并请求普通上锁，保留连接和已有心跳。收到 `TAKE/3` 接管以后，若由别处解锁，X、网页退出以及手柄丢失、断网或输入超时均请求普通上锁，不继承出力权限。即便首条 `POLL/3` 没有收到应答也适用。预送时若发现未由本轮申请的解锁，结束会话并请求上锁。网页退出先等上锁，再发 `stop` 断开。待命和回显不干预飞控。飞控自行上锁时结束操纵，禁止自动解锁。
- 上锁请求每隔 500 ms 最多重发一次，总窗口 2 s。上锁接受回执与新上锁状态齐全即可确认。回执缺失或拒绝后，只有收到源时刻至少晚于首次上锁请求 500 ms 的新鲜上锁状态才可恢复。重发不刷新首次请求时刻。未确认上锁或未收到退出回执，网页保留告警。普通上锁可能被飞控拒绝，没有强制请求。
- 手柄丢失、输入或输出停顿达到 150 ms、飞控状态超时、模式或解锁周期变化、重名发布者及读端失配均撤销权限。中立尾帧和普通上锁分开判断。已提交 ARM 后即使退出 Offboard 也尝试上锁，只有仍控制输出时才补发中立。程序强杀、失电和串口断链依靠飞控自身保护。每次重连须经网页确认以及新的上锁和回中检查，才能重新预送。串口 Agent 换源会终止原操纵并清空旧报告。默认状态时限为 750 ms，未来时间上限仍为 2 ms，需在艇上核对时间偏差。
- [上电待命](../README.md#auv2-jetson-services)区分估计、回显、执行三个服务。启动脚本在有线地址就绪且非回环 IPv4 地址集稳定约 10 秒后放行。估计器单独异常会重启，串口仍由同一 Agent 持有。停止执行服务时留出约两秒处理普通上锁，通过 `PartOf=` 与 `After=` 安排它在估计服务停止或重启时先于串口退出。

<a id="auv2-px4-readback"></a>

**6C 参数怎样影响手柄和估计（2026-12-24 至 25 日）。** [本艇实读值和检查顺序](../README.md#auv2-6c-readback)对应 PX4 `672f8660e0`。25 日已在这台 6C 上完成[同号 AUX 分配、双向和失联配置](../README.md#auv2-bench-settings)。八路范围读回 1100–1900 µs，零请求理论值和上锁设定均为 1500 µs。清除 X/Y 旧安装偏角后，[飞控静置姿态](../README.md#auv2-level)接近水平。以下用 24 日改前参数解释风险。脉宽按源码推算，尚未在引脚上测量。

1. **零请求和上锁分开验。** [PWM 驱动](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/drivers/pwm_out/PWMOut.cpp#L149-L162)关闭未分配功能的通道。若仅把 Motor1–8 迁至 AUX，[直通消息](../src/rov_auv2_output/src/output_node.cpp)将前八位标成可逆。[电机转换](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/lib/mixer_module/functions/FunctionMotors.hpp#L80-L122)保留有符号零值，[输出换算](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/lib/mixer_module/mixer_module.cpp#L540-L567)按 MIN 和 MAX 插值得 1500 µs。Motor 不使用舵机的 CENT。上锁、无效电机值走 DIS，即 1000 µs。飞控若触发终止输出，[FAIL 为 −1 时取功能默认值](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/lib/mixer_module/mixer_module.cpp#L684-L701)，电机默认值为无效，仍走 DIS。上锁值和工作零点不同，[启动过渡](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/lib/mixer_module/mixer_module.cpp#L573-L651)也要单独测。正常退出 Offboard 不一定进入终止输出。
2. **切换命令来源可能改变零点。** [PX4 原生分配器](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/control_allocator/ControlAllocator.cpp#L750-L778)把 `CA_R_REV` 和运行中的可逆掩码合并。若某位未置位，输入零会被换算到单向起点，负值被置为无效。输出端的 REV 只反转方向。当前八桨的 Jetson 直通与 PX4 接管后的两条路径都要核，尤其不能用四旋翼的分配几何控制水下艇。
3. **失联动作需要量到最后。** [本版参数定义](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/commander/commander_params.yaml#L214-L253)中，`COM_OF_LOSS_T=1` 表示等待 1 秒，`COM_OBL_RC_ACT=0` 请求位置模式。若不可用，[飞控进一步检查高度和增稳模式](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/commander/failsafe/failsafe.cpp#L778-L818)，还要检查手动输入。URGC 发给 Jetson 的四轴数据不直接充当 PX4 遥控器。预期模式不可用时可能[继续降级](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/commander/failsafe/framework.cpp#L554-L637)。枚举 7 为上锁。24 日保留原值。25 日用户选择在隔离台架将这项改为 7，验证期间保持推进器动力和信号断开。实艇采用前还要评估断推后的浮沉及回收条件。
   - [Offboard 检查](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/commander/HealthAndArmingChecks/checks/offboardCheck.cpp#L40-L52)以最后一条 `offboard_control_mode.timestamp` 判断新鲜度。失联且当前模式要求该信号时，若选择 [Disarm，会直接返回上锁动作](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/commander/failsafe/failsafe.cpp#L782-L791)。本机另有 `COM_FAIL_ACT_T=5` 秒，[通用延迟逻辑](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/commander/failsafe/framework.cpp#L502-L514)明确排除 Disarm，故此处不再加 5 秒。台架分别记录笔记本最后一包、Jetson 最后一帧有效心跳、飞控上锁、AUX 回中和实际停桨的时刻。如果只有笔记本断网而心跳仍在，飞控这项超时不会因断网直接触发。
4. **安装补偿已经在 IMU 数据里。** [飞控读取安装角](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/lib/sensor_calibration/Utilities.cpp#L198-L218)，按[安装旋转顺序](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/lib/sensor_calibration/Accelerometer.cpp#L146-L152)和[加速度计校正](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/lib/sensor_calibration/Accelerometer.hpp#L85-L91)处理采样。[VehicleIMU](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/sensors/vehicle_imu/VehicleIMU.cpp#L565-L571)发布修正后的速度增量，[选源模块](https://github.com/PX4/PX4-Autopilot/blob/672f8660e0b4347742504f8e51deb3cecec1f567/src/modules/sensors/voted_sensors_update.cpp#L208-L222)将其除以积分时长，送入 `sensor_combined`。本机基础旋转和 Z 偏角都为零。对水平静止时向上的比力，先绕 X 转 −4.208213°，再绕 Y 转 −8.308871°，得到的方向已经倾斜。按同一旋转的逆变换核对独立水平尺读数，不能把截图残差直接写进飞控。

#### 共用的数据和需要区分的能力

| 层 | 共用 | 按平台、任务选择 |
|---|---|---|
| 导航 | 同一条轨迹的规划和跟踪共用一个活动状态源。`odometry` 发布同一时刻的位姿、机体系 twist 和有依据的协方差。配套状态报告本地位置、地速、深度、航向的有效性、最近观测年龄、来源及重置序号。 | Hippo 仿真用真值，Hippo 实验用已有 USTROV + 标签后端。八桨以 Jetson 自研 ESKF 为目标反馈源，接闭环前用独立参考验证，飞控 EKF2 另录对照。航向由已标定的航向观测或显式局部初始航向定义。 |
| 规划和轨迹 | 统一目标、坐标、有效时间、轨迹版本和未来参考窗口。第一步共用已实现的水平固定 S 弯，以后共用地图查询、二维搜索和有时间的轨迹。 | 平台提供艇身包络、可用运动轴、航向策略、速度/转速/制动范围。前进型艇的航向通常随切线转；能横移的八桨艇可为巡检保持独立艇首方向。二维任务与全三维规划各自声明能力。 |
| 控制和分配 | 共用带单位的机体合力、力矩，以及时效、限幅和执行反馈的约定。 | Hippo 仿真保留原 PD 和 13 状态、4 输入 NMPC。八桨先做无量纲手柄开环，自动闭环用 PID，按实测几何和逐桨能力分配。后续上 NMPC 时另建八桨动力学和约束。 |
| 输出 | 控制算法输出带单位的期望及可实现合力和力矩。每个任务只有一条执行输出链。 | Gazebo 桥与真实 PX4 输出适配分开。八桨优先在 Jetson 分配到每桨，Pixhawk 完成通道映射和输出保护。若以后改成向飞控发送合力和力矩，则同时移交分配权，避免两端重复分配。 |

拟以 XML launch/YAML 分别选 `vehicle`、`state_source`、`planning_mode` 和 `map_source`。例如八桨艇可选 `vehicle=auv2, state_source=eskf_dvl, planning_mode=fixed_s, map_source=none`；换成 `planning_mode=local_replan, map_source=static_grid` 时用人工图测试绕行；以后把地图源设为 `sonar_grid`。在无避障任务中，启动与 READY 均不依赖声呐。在需要避障的任务中，缺图或图过期要触发任务约定的等待/制动。DVL 锁底测速独立于前视声呐的障碍地图。这些组合名是拟议接口；现行可运行的规划开关仍是 `reference_mode=line|fixed_s`。

#### 接 DVL 改哪几处

1. **ROS 驱动适配。** `rov_auv2_estimation` 已接标准化 `BottomTrack`，后续 A50 驱动负责给出这一路输入，保留设备源时刻、速度、协方差、锁底质量、跟踪模式和坐标系。平台配置记录 DVL 相对 IMU/参考原点的旋转和平移、设备时钟与 ROS/PX4 时钟的换算。参考工作区 PanorAUV 的 `dvl_bridge.py`；该实现用接收时刻、直接把原速度标为 base_link，新艇不能据此认定安装方向已补偿。设备若已旋转输出，记录约定以避免双重变换。
2. **数学更新。** 八桨独立数学副本的 `Eskf::updateDvl()` 已实现锁底速度更新。若已将测量轴转到机体系，预测 DVL 安装点地速为 `R_NBᵀ v_N + ω_B × r_BD`。其中 `R_NB` 为机体到 NED 的旋转，`v_N` 为 IMU 参考原点的对地线速度（m/s），`ω_B` 为扣除陀螺零偏的机体角速度（rad/s），`r_BD` 为 IMU 原点指向 DVL 的机体系位移（m）。使用一致的速度符号，按误差注入约定推导雅可比，旋转测量协方差，做创新门控。锁底丢失跳过该观测，并增长不确定度；对水速度需要另建含水流的模型。设备积分轨迹与其原始速度相关，首版只融合锁底速度。
3. **时序与初始化。** 在估计节点按测量时刻排队。录包与实时入口均按接收顺序处理，迟到观测按源采样时刻回放，超过时效或历史窗口则拒收。当前滑翔机部分观测函数忽略传入的时刻。已使用固定参考气压和相对航向初值，后续按[显式压力标定](#auv2-pressure-reference)更新参考。后续接 GPS 时另设原点，在水面定位有效时把经纬度投影到本地 N/E，补天线杆臂后走 `updateGps()`；水下允许 GPS 中断。DVL 提供地速、积分得到相对位移，绝对水平位置与地理航向仍取决于可用锚点、机动及误差增长。GPS 重捕后保持局部控制坐标连续，通过世界到局部的变换或显式重置事件处理修正。
4. **后续完整里程计。** 当前部分观测用 `AuvEstimate` 和 FRD。接入完整里程计时，将位置、速度、姿态和协方差一起换算到约定的 ROS 世界系与 FLU 机体系。标签世界可能仅局部 Z 向上；有地理标定才赋予东/北含义。控制器按任务检查状态质量；只新增 DVL 时，规划器、B 样条、NMPC 求解公式和分配器均无须了解 DVL 协议。[Jazzy Odometry 定义](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg) · [PX4 坐标和时钟](https://docs.px4.io/v1.16/en/ros2/user_guide.html#ros-2-px4-frame-conventions)

#### 八桨改动与实施顺序

<a id="auv2-geometry"></a>

**12 月 18 日几何复算。** 依据 AUV2 装配简图第 2 页，取主耐压筒几何中心 O、机体系 FRD（前右下）。T1–T4 是水平 45° 组，T5–T8 是垂直组，两组内部均按前右、前左、后右、后左排序。图纸位置由毫米换成米，轴向归一化。对每桨用位置向量叉乘单位推力方向得到力矩系数。按力在前、力矩在后的行序重算六行八列，矩阵秩为 6，48 项均与图中五位小数相符。

举例，若 T5–T8 各产生图示正向 1 N，合力为向上 4 N，FRD 的 Z 分量为 −4 N，关于 O 的合力矩为零。四个垂直桨的横滚力臂只有 36 mm，俯仰力臂为 277.5 mm。水平桨低于 O 51.5 mm，前进和横移还会产生俯仰与横滚力矩。实际控制需结合重心、重浮力、反扭矩及正反推力界核验。

**定深还要查推力余量。** 若实测净浮力向上，水平定深时需要垂直桨持续向下施力，即图中的负推力方向。用各桨实测反推力、死区和重心偏移检查能否平衡净浮力，并保留横滚和俯仰的差动余量。实际姿态恢复力矩还受重浮心位置影响，不能仅按力臂选定是否关闭横滚控制。

图纸 P/N 只表示建议桨叶手性，CAD 装配后缀、桨号、电机旋向、Motor 功能和接线端口分别记录。实测重心后重算力矩行。接到 ROS 的 FLU 机体系时，力和力矩各自保留 X 分量，Y、Z 分量取反，只转换一次。原 USTROV 混控以力矩在前，禁止把本表直接填入混控参数。

**分配器离线检查。** 按 T1 至 T8 排列，有两组独立的零合力与零合力矩测试输入。以牛顿为单位，分别为 `(1, 1, −1, −1, 0, 0, 0, 0)` 和 `(0, 0, 0, 0, 1, −1, −1, 1)`。仅用于检查几何矩阵的列顺序与符号，不作为电机指令。

[Auv2Allocator::create()](../src/rov_control_core/src/tracking/auv2_allocator.cpp) 按每桨轴向和相对参考点的力臂生成六行八列的几何矩阵。把某一桨的上下界都设为零可模拟失效。每个轴的误差分别除以 `error_scale`，前三轴尺度单位为 N，后三轴为 N·m。缩小某轴的尺度会提高该轴在饱和时的相对权重。默认尺度与推力上限只供算例使用。

`allocate()` 从零推力开始，在未触界的桨上用奇异值分解求加权最小二乘解，只走到最先碰到的边界，再根据梯度释放能继续降低代价的桨。输出前复核各方向的一阶最优条件。数值溢出或迭代不收敛时返回失败，调用者不能取失败结果发命令。不同逐桨解可产生同一合力和力矩，当前不保证全局最小功率或指令连续性。后续实装还要检查速率约束、反推曲线、死区和切换过程。[回归用例](../src/rov_control_core/test/test_auv2_allocator.cpp)覆盖可达目标、双向不对称饱和、换序、参考点移动、单桨与双桨故障。

**后续 NMPC。** 原 Hippo NLP 固定四输入、每阶段步幅 17 和四桨限值。换成八桨需同步调整数值预测、符号动力学、约束、解的拆包、显示与执行历史，重新辨识、整定和测时。首版 PID 无需启用 [CasADi/IPOPT 构建选项](../src/rov_control_core/CMakeLists.txt#L56-L58)或 [NMPC ROS 节点](../src/rov_control_ros/CMakeLists.txt#L71-L79)。[原模型与优化约束](../src/rov_control_core/src/nmpc/nmpc_problem.cpp) · [原四桨分配](../src/rov_control_core/src/tracking/hippo_allocator.cpp)

| 批次 | 可单独执行的工作 | 验证与交付 |
|---|---|---|
| 1 共用状态入口 | 保留现有 Hippo 基线；先定义帧/原点、时钟、Odometry/健康状态和平台配置。用真值与仅记录的估计流分别跑同一上层输入。 | 单一状态发布源；轴向、单位、时间与质量一致。已有 Hippo 直线和 S 弯回归。 |
| 2 八桨估计 | 纯数学 ESKF 与板级代码分开。IMU 实包、合成压力与 DVL 已验证，待在伴随计算机上只读运行并补水面 GPS。 | 静止、直行、偏心安装原地转向、DVL 失锁、迟到、上浮 GPS 重捕；按观测保存创新、接受原因、速度/位置误差和重置。 |
| 3a 八桨手柄开环 | 先核对双杆四轴、回中和重连，再做地面站到 Jetson 的记录与回显。 | 单轴和组合方向与图纸相符。失联、停止、过期包和旧会话均不能保留有效操纵。随后另验实际输出与断链保护。 |
| 3b 八桨 PID 与输出 | 几何和输出核对可与估计并行。先离线验证分配、积分限幅和状态失效，再在八桨仿真用真值闭环。Jetson 回放或只读运行时记录预期逐桨值，不发给飞控。 | 检查单轴、组合受力、饱和与故障通道，记录误差、预计可实现的力与力矩、控制超期。独立验证输出许可和断链保护后，按状态与动力能力逐轴验收。水平 S 弯留作后续任务。 |
| 4 可选避障 | §7.8 的人工地图单柱工作可与第 2、3 批并行。两平台分别提供膨胀半径、制动与转向约束；最后接声呐地图。 | 同一平台在无地图任务下正常运行；有图时检查净空、换轨与缺图策略。两艇分别验收，不沿用另一艇的误差或制动数据。 |

## 8. 既有PD基线验证与完成范围

既有PD基线已完成纯数学、ROS接口以及原Hippo实际Gazebo闭环三层验证；本节不代表新增NMPC已完成Gazebo控制验收。验收覆盖前进、斜向、身后目标、返回原点、运动中换目标、错误目标保留任务、停止/暂停归零与复位不自动重启；正式测试和数值结果统一维护在README §10，避免重复两份数字。

该结果属于无外加水流、真值反馈、原模型的水平基线。未验证避障、长期横流、传感器融合、PX4 HIL或真机性能。pool.xacro无池壁碰撞体，活动盒只约束中心点。暂停世界恢复可显式复位，重置世界仍建议重启完整launch。

## 9. B 批：Hippo 状态接入与轨迹预览的具体设计

设计日期 2026-09-30；2026-10-02 用户“开始执行”确认后已实现。本批完成状态、坐标、仿真时间与参考显示接通；首轮真正的 SIL 闭环继续按 C/D 的纵向 PD＋姿态保持推进。新增 14 个 C++ 测试通过，实际 Hippo 的预览、暂停、故障/复位及改名实例已运行；已发现的世界重置限制和结果统一见 README §7。

### 9.1 系统目标与复用范围

从运行中的 /uuv00/odometry 得到统一 RobotState；用户 start 后，从当前点沿当前水平朝向生成一条 0.2 m 的教学参考轨迹；RViz 显示完整路径和随仿真时间变化的参考姿态，同时显示原始 Odometry。

复用 A 批全部数学接口与 Result<RobotState>；几何/轨迹公式不变。复用 USTROV 仿真、状态桥、TF 和已有唯一 mixer。B 批只订阅状态，不创建 thrust_setpoint、torque_setpoint、thruster_command 发布者。视觉、估计器切换、PX4 与旧独立俯仰测试不进入本批。

B 不使用“机器人是否静止”判断参考图形能否生成；其参考允许在机器人被动漂移时预览，明确标为 PREVIEW。C 的真实控制启动必须补齐前向、起速、姿态和工作空间条件；不能拿 B 的预览成功当作可执行性证明。

### 9.2 完整数据流

~~~text
preview.yaml + launch 参数
    → loadConfig() → PreviewConfig
/clock → ROS 时钟                     steady clock → 接收间隔/暂停过久检测

Hippo 真值 → fake_state_estimator → /uuv00/odometry
    → StateAdapter::convert()（检查 frame/数值/时间，v_B 转 v_W）
    → latestState_ + 接收时刻 + 状态有效标志
    → start 服务
    → createTrajectory()（当前点、水平朝向、目标位移、空间范围）
    → plan() → create() → 保存 trajectory_ 和 t0_
    → makePathMessage() → planned_path（RViz）

每次 onTimer()
    → 检查状态年龄与时钟
    → t = now_ros - t0
    → trajectory.sample(t)
    → publishReference() → reference_pose（RViz）
    → projectProgress() → 实际沿线进度/参考进度等诊断
    → publishDiagnostics() → diagnostics
    → rosbag2 保存输入状态、参考、诊断和 /clock
~~~

参数只在创建节点时读取，本批运行中不支持热改参数。状态、参考计算、服务与计时回调使用单线程 executor，避免读取半更新的快照。Path/参考 Pose 是显示输出，后续控制仍直接读取 C++ ReferenceSample。

### 9.3 数据结构与内部状态

| 类型/成员 | 内容及单位 |
|---|---|
| RobotState / ReferenceSample / ProgressState | 复用 types.h，W=map，B=vehicle_name/base_link，m/s/rad |
| PreviewConfig（放在预览节点头文件） | world/body frame、相对长度 m、MotionLimits、WorkspaceBounds、显示点数、wall timer 周期、ROS 状态年龄与 wall 接收间隔阈值 |
| PreviewStatus（同一头文件） | WAIT_STATE、READY、PREVIEW、FINISHED、FAULT；PREVIEW 无控制权限 |
| StateAdapter::lastStampNs_ | 上一份已接受的消息时间戳，初始为空；拒绝的消息不能更新时间状态 |
| latestState_ / lastReceiveSteady_ | 最新有效状态和该有效消息的接收时刻；非法数据不得刷新“状态新鲜” |
| trajectory_ / t0_ | start 时一次性创建的轨迹和仿真起始时间；不跟着实际位置漂移而重建 |
| lastRosTime_ / nextDiagnosticSteady_ | 检测时间倒退、限制诊断发布频率；不把 wall 时间当作轨迹进度 |
| status_ / reason_ | 当前阶段和中文原因，提供服务响应、屏幕日志与诊断 |

### 9.4 文件、类和每个函数

以下是 B 批实际新增的 C++ 实现文件；已有数学核心只被链接，不增加 ROS 依赖。

| 文件/类/函数 | 输入 → 输出 | 内部状态、步骤及调用 |
|---|---|---|
| rov_control_ros/include/rov_control_ros/state_adapter.h + src/state_adapter.cpp / StateAdapter(worldFrame, bodyFrame) | 期望坐标名 → 适配器 | 保存 frame 名与可空上一时间戳，不订阅话题 |
| StateAdapter::convert(odom) | nav_msgs::msg::Odometry → Result<RobotState> | 检查 frame、有限值、四元数、时间戳格式/单调性；小误差归一化；旋转 v_B；成功才保存时间戳。失败复用现有错误码并给具体中文原因 |
| StateAdapter::reset() | 无 → 清除时间历史 | 用于显式故障复位/仿真新时间段；不改变 frame 约定 |
| trajectory_preview_node.h + src/trajectory_preview_node.cpp / TrajectoryPreviewNode(options) | NodeOptions → ROS 节点 | 调 loadConfig；创建适配器、订阅、显示发布者、服务、wall timer；初始 WAIT_STATE |
| loadConfig() | 已声明的 ROS 参数 → 经校验 PreviewConfig | 检查数组长度、有限值、正周期/限制、有效边界、非空 frame、显示点数；非法则拒绝节点初始化，不静默换默认 |
| onOdometry(msg) | 一条消息 → 更新有效快照或丢弃该帧 | 调 convert；成功保存状态与 steady 接收时间；坏帧不刷新有效接收时间，持续无有效数据才超时停止 |
| isStateFresh(nowRos, nowSteady) | 两种当前时间 → Status | 检查有状态、ROS 时间年龄、明显未来时间、wall 接收间隔；只读检查，用于 start 和 timer |
| createTrajectory(state, config)（命名空间纯函数） | 当前有效状态＋配置 → Result<QuinticTrajectory> | 水平投影 q_WB*[1,0,0] 并归一化为 d；p_goal=p_current+length*d；调用 A 批 plan/create；水平朝向近零时拒绝；无持久状态 |
| onStart(request, response) | Trigger → 成功/拒绝原因 | 只在 READY/FINISHED 且状态有效时调用 createTrajectory；固定 t0、保存轨迹、发布完整 Path 后进入 PREVIEW；FAULT 必须先 reset_fault |
| onStop(request, response) | Trigger → 停止结果 | 调 clearRun；回 READY 或 WAIT_STATE，不发布执行器消息 |
| onResetFault(request, response) | Trigger → 复位结果 | 清轨迹和旧状态、调用适配器 reset、重新等待有效消息；不自动开始预览 |
| onTimer() | wall tick → 参考/状态更新 | 先检查 ROS 时间倒退与状态时效；ROS 时间不前进则不推进参考；活动期间按 ROS 时间 sample，末端发布一次后 FINISHED；诊断降频发布 |
| makePathMessage(trajectory, epoch, count, frame)（命名空间纯函数） | 轨迹＋开始时间＋显示点数＋世界 frame → Result<nav_msgs::msg::Path> | 检查点数/采样结果；仅 start 时均匀采样含首尾的显示点；位置/姿态来自同一轨迹；不在 timer 重建数组 |
| publishReference(sample, stamp) | 单点参考＋ROS 时间 → PoseStamped 发布 | 按 world frame 填位置/四元数；当前参考速度等通过诊断给出，不谎称 Pose 包含速度 |
| publishDiagnostics() | 阶段、快照、时序、参考/投影 → DiagnosticArray 和状态转换日志 | 包含阶段、原因、两种年龄、s/v_s 及参考值、T；常态约 1 Hz，状态转换时立即发布 |
| clearRun(nextStatus, reason) | 下一阶段及原因 → 清除活动轨迹 | 清轨迹/t0，发布空 planned_path 撤销旧路径，更新阶段；保存有效反馈与否由调用方明确处理 |
| src/preview_main.cpp / main(argc, argv) | 命令行 → 返回码 | init → 创建节点 → 单线程 spin → shutdown；无计算公式 |
| test/test_state_adapter.cpp | 构造 Odometry → 断言 | yaw=90° 时 body-x 变 world-y；错误 frame/四元数/NaN/时间顺序；错误不污染上一有效时间；reset 后接受新时间段 |
| test/test_preview_math.cpp | 已知姿态、位置、轨迹 → 断言 | 水平目标方向与长度、Path 首尾和 frame/时间；将无 ROS 状态的计算辅助函数做成可直接调用的方法，避免只测试 private 回调实现细节 |

createTrajectory 和 makePathMessage 在同一节点头文件中声明为命名空间纯函数，源码定义；由节点与测试共用，不另外建立“框架”类。最终签名按上述输入输出落实，算法核心仍不依赖消息类型。

新增构建声明：rov_control_ros/CMakeLists.txt 和 package.xml，链接 rov_control_core，依赖 rclcpp、rcl_interfaces、nav_msgs、geometry_msgs、diagnostic_msgs、std_srvs 及测试工具。rcl_interfaces 用于拒绝运行时参数修改，避免参数显示值与内部配置不同。rov_bringup/CMakeLists.txt 和 package.xml 只安装 launch/config/rviz，声明预览节点与仿真/RViz/launch_xml 运行依赖。此处不提前链接 GeometricController，C 批执行适配器再链接 ustrov_control。

### 9.5 启动、参数和 ROS 1 迁移

| 新增声明文件 | 职责 |
|---|---|
| launch/hippo_sim.launch | ROS 2 XML 包装，include 外部 top_hippocampus_complete.launch.py；设置 vehicle_name、use_sim_time=true、start_gui |
| launch/trajectory_preview.launch | 只启动自研 trajectory_preview_node 与可选 RViz；节点名固定 trajectory_preview，namespace=vehicle_name |
| launch/hippo_preview.launch | include 上述两个 .launch，一次启动一套 Hippo 和预览 |
| config/preview.yaml | 参数类型与教学起步值：length=0.2 m、v_max=0.08 m/s、a_max=0.1 m/s²、T_min=0.1 s；world=map；显示点数 101；其余时效/边界按本机模型明确配置 |
| rviz/trajectory_preview.rviz | Fixed Frame=map，显示 Odometry、planned_path 和 reference_pose；命名空间通过启动配置/话题重映射处理，验证 uuv00 后再验证改名实例 |

空间边界已按模型和生成位姿核验后写入：pool.dae 的 unit=0.2、Z_UP，平移 (1,2,-1.5) 后可视外包围约 x[-0.101,2.101]、y[-0.101,4.101]、z[-1.515,0.05] m。预览盒选 [0.8,0.5,-1] 至 [1.8,1.7,0]，只作为起始位置附近的参考中心活动范围；没有把可视网格当作碰撞/安全验证。0.2 m 等数值仅是预览例子，闭环增益/限幅另行设计。timer=0.02 s，ROS 状态最大年龄=0.25 s、未来容差=0.05 s、steady 接收最大间隔=2 s，均在 YAML 中说明。

本机 /opt/ros/jazzy/lib/python3.12/site-packages/launch_xml/parser.py 的 get_file_extensions() 明确包含 launch.xml、xml、launch，所以 .launch 后缀可直接使用。所有自有入口采用 .launch；USTROV 作为外部依赖保留其现有 Python 入口，由 XML include 复用，不把重写第三方启动作为学习前置项。

| ROS 1 习惯 | ROS 2 XML |
|---|---|
| node 的 type | exec |
| node 的 ns | namespace |
| $(find 包名) | $(find-pkg-share 包名) |
| $(arg 参数) | $(var 参数) |
| rosparam file | node 内 param from |
| roslaunch 包 文件.launch | ros2 launch 包 文件.launch |
| 全局 use_sim_time | 每个需要仿真时间的节点设置 use_sim_time |

迁移依据：已读 [ROS 2 Jazzy 官方迁移说明相关章节](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/How-To-Guides/Migrating-from-ROS1/Migrating-Launch-Files.rst)；后缀依据本机已安装源码。launch API 的具体接法在实现后通过 --show-args、实际启动和节点/话题核验。

### 9.6 时钟、QoS 和失效行为

- Odometry 订阅使用 SensorDataQoS、keep_last(1)，及时消费状态；显示输出和诊断采用可靠 QoS，完整 Path 用 transient-local 保存最新图形，便于稍后开启 RViz。
- 假设输入 pose 在 map、twist 在 vehicle/base_link；帧名不匹配则报错，不能通过改字符串冒充完成坐标变换。本批不提供任意 TF 查找。
- 消息四元数接近单位时只修正舍入误差；零值、明显非单位、NaN/Inf 直接拒绝。q 和 -q 表示同一旋转，验收看旋转结果。
- 轨迹使用 ROS 时间；wall timer 只负责定期检查与发布。短暂停仿真时参考冻结，超过显式 wall 接收间隔则 FAULT。仿真恢复/时间倒退后需显式复位与 start，不静默恢复旧轨迹。
- 到 T 后参考停在终点，阶段为 FINISHED；它只表示参考播放完成，不表示机器人已到达。B 不用位置误差判定任务成功。
- start 的“成功”只表示生成预览参考成功；C/D 中的控制使能和 PX4 arm 是不同概念。

### 9.7 如何运行和判断这一批通过

已验证的构建/启动命令集中在 README §5–6，不重复维护第二套。操作：source 三层工作区 → colcon 构建新包 → hippo_preview.launch → start 服务 → 看 RViz 与 diagnostics → stop；已有 Hippo 时只启动 trajectory_preview.launch。路径移动后本次产物放 build/batch_b 和 install-b。

验收按实际顺序：

1. C++ 状态转换测试通过，特别是 yaw≈90°；默认 Hippo 朝世界 +y，前向目标因此约为 p_current+(0,0.2,0)，不固定沿世界 +x。
2. --show-args 能解析自有 .launch，launch 后仅一套 Gazebo、bridge、state_estimator、mixer，以及一个预览节点。
3. planned_path 起点与 start 时的实际位置一致，终点/姿态和核心采样一致；RViz Fixed Frame=map。
4. /clock 停止时参考不推进，长暂停/时间回退/非法状态给明确诊断，恢复不自动开始。
5. 预览节点在执行器话题没有发布者端点，排除把“无位置变化”误当作无命令证据。
6. rosbag 可读到原始 odometry、参考 Pose 和诊断；记录明确为预览验收，不写“闭环跟踪成功”。

后续 C1 的方向/死区核验已完成，见 §11；当前水平闭环见 §1–8。实现采用自己的物理姿态 PD 与推力分配，没有接入原拟议的上游姿态库封装。

## 10. 合并保留的环境、算法细节与维护约定

### 环境与模型

- 09-30 核对 Windows USTROV 和 WSL ~/rov_sim/USTROV 均为 b1208e50，工作树干净；ustrov_sim、ustrov_control、rov_control_core、rviz2 可发现，上游 --show-args 成功。当时无 Hippo 进程；未把这些检查当作新闭环结果。
- 默认启动树：top_hippocampus_complete → start_gazebo（empty.sdf、pool、/clock）＋spawn_hippocampus（hippo3、唯一 mixer）→ spawn_vehicle（状态桥、真假估计、TF）；相机/AprilTag 默认关闭。
- 初始生成位置为 (1.3,1.0,-0.5) m，yaw=1.5708 rad。运行后位置会因浮力等改变，规划起点必须取有效实时状态。
- world/empty.sdf 为世界与步长配置；pool.xacro 是可视模型、没有池壁碰撞；hippo3.xacro 与 hippo3_params.xacro 为机器人与参数；上述值属于 Hippo，不能当作真实四推进器 ROV 的标定。
- 真值/压力配置目标频率分别约 50/100 Hz；不能把配置值当实测消息率。模型有 IMU/压力/真值；当前默认没有 DVL/GPS/声呐测量来源。fake_vision 不依赖图像；真实 estimator 输出接口需另适配。
- 附加质量参数在已读水动力插件中用于科氏项，未见对应 M_A*νdot 加速度项；MPC 建模前需做受控激励核验，不直接把参数相加称为有效惯量。
- 自研算法不依赖具体仿真引擎；当前用 Gazebo 建立反馈与控制工程。MuJoCo/MarineGym 在有明确并行学习需求后再评估；真实视觉直接在最终成像设备上验证，预算和场地需求按根目录记录保留。

### A 批实现中应理解的细节

- 有效盒已减去机器人尺寸/余量，contains 包含边界；只有在空旷凸盒内才能靠两端点判断线段不越界。
- LinePath 私有构造使外部不能跳过 plan 检查；L≤1e-9 m 返回 NO_MOTION，不构造零方向路径。
- projectProgress 不裁剪实际 s；cross_track_W=(p-p0)-d*s，depth_offset_m=-cross_track_W.z()。后者为相对投影点的偏差，不是传感器绝对深度。
- chooseDuration 使用 long double 中间量，并在转换到 double 向下舍入时用 nextafter 向上修正；这些是浮点计算处理，不是额外物理余量。
- sample 的位置多项式后半段使用 h(τ)=1-h(1-τ) 减少消减误差；两端外侧返回精确起终点与零速度/加速度。时间字段仍保留查询 t。与静止段拼接为位置/速度/加速度连续，jerk 不保证连续。
- sampleHorizon 要求调用者先设置 buffer.size≥count；先全部检查，再写前 count 个元素，失败不部分改写；不 resize，尾部不变，超过 T 的参考保持终点。
- Result<T> 成功才可读取 value()；读取失败结果会抛 bad_optional_access，属于调用者编程错误。库不读取 ROS 时钟、不自行恢复运行。
- 21 个测试的具体范围、0.2 m 数字例子及运行命令统一在 README；不用另开逐批汇报文件重复维护。

### Git 与文件维护

自研包使用 rov_ 前缀，依赖方向为 ROV_Control → USTROV。2026-10-02 用户已将两者放入 Control_Sys_AUV 主仓库，USTROV 为固定 commit 的 Git 子模块；沿用这一组织，不再另加重复的版本清单。必要的上游修复独立维护，本次无上游修改。仿真子集不需 PX4 underlay，完整硬件工程再按依赖加载。保留一份自研源码，通过 WSL /mnt/c/DeskFiles/MPC-Mamba/Control_Sys_AUV/ROV_Control 构建，不另建会分叉的编辑副本。主仓库 AGENTS.md 按用户要求暂时忽略；正式 C++ 单元测试源码继续受版本管理。

文件约定：README 放当前可执行步骤与结果；本文件维护设计和下一批接口；MPC_LEARNING_ROADMAP 保留理论/选型。根目录规则、证据和决策分别维护。删除重复过程稿前迁移有效信息并修复链接；不新增仅复述进展的日报/批次 .md。

## 11. C1：执行通路、死区和方向核验（2026-10-03，已确认并实现）

### 11.1 源码证据与实施顺序

先核读本地固定版本的 mixer、消息、GeometricController、generic 推进器模型及 Hippo 引用关系，用户确认后实现并进行输入试验：

1. Hippo 的 `hippocampus_normalized_default.yaml` 输入为 `[Mx,My,Mz,Fx,Fy,Fz]`；单个有效通道对每台推进器的系数绝对值为 0.25，Fy/Fz 列为零。此配置的推力到转速转换为恒等映射；未饱和时单通道 effort=u，对应电机命令绝对值 0.25|u|。
2. generic 推进器最大转速 3000 rpm=50 rev/s，先计算 `F(n)=0.003313*n*n+0.1086*n-0.8576`，再将负值裁成零。正根约 6.57718 rev/s，因此非零稳态推力要求电机命令超过约 0.13154，对应单通道 effort 超过约 0.52617。
3. 上述阈值是源码推导，条件为仅一个通道非零、其余清零、当前模型及混控配置。C1 已核对运行参数：effort=0.4 时四台推进器报告推力均为零；|effort|=0.6 时峰值各约 0.14325625 N，与公式一致。这是两个幅值点的验证，没有用密集扫描测定精确阈值；不外推到多轴叠加或真实设备。
4. `SimpleMixer::ApplyInput()` 没有使用配置中的 `input_limits` 做逐通道限幅；`GeometricController::Update()` 也没有限幅。自己的发送边界必须校验命令，不能只看配置名或头文件说明。

因此先比较零输入、阈值以下输入、刚超过阈值的正反输入，再选 PD 增益。保持上游模型和混控不变，不通过删掉常数项或改混控系数掩盖死区。

### 11.2 系统目标与复用范围

C1 新增一个 C++ 节点，发送有限时长的单通道脉冲，记录实际运动、命令与 mixer 输出，验证方向和停止行为。它是执行通路试验，尚无参考误差反馈控制。

- 复用 StateAdapter、RobotState/Result、Hippo 仿真和唯一 mixer；原预览入口保留，不借预览 start 使能控制。
- 本批不接 PD、姿态保持、MPC、真实估计器、PX4 或相机。姿态/位置反馈用于监测和终止试验，不用于持续稳定控制。
- 只选 surge/roll/pitch/yaw 中一个非零通道，其他通道与 Fy/Fz 显式置零。每次 start 只执行一次配置好的脉冲，不自动遍历所有轴。
- 当前水平闭环复用 C1 的方向证据，另建物理力/力矩分配入口，不复用 normalized effort 消息封装；probe 保持独立试验职责。

### 11.3 数据流、时间和消息语义

```text
actuation_probe.yaml + XML 参数 → loadConfig → 固定 ProbeConfig
odometry → StateAdapter::convert → latestState_ + steady 接收时刻
  → 检查状态/命令来源 → READY → start → 保存起始状态与 t0

wall timer（名义20 ms）→ 时效/时钟/边界/相对运动检查
  → ROS 时间前进时 samplePulse(elapsed, config)
  → HippoEffortCommand（无量纲）→ makeActuatorMessages
  → thrust_setpoint + torque_setpoint → 唯一 mixer
  → thruster_command → static_bridge → Gazebo → 新 odometry

thruster_command → onThrusterCommand → 缓存输出和接收时间
阶段、配置、时效、故障 → diagnostics
rosbag2 → /clock、odometry、两类 setpoint、thruster_command、diagnostics
```

两条 ActuatorSetpoint 的 ignore_x/y/z 都为 false，所有字段显式赋值，防止保留旧缓存。两次 publish 不是原子操作：第一条可能与上一周期另一类输入组合；先在基线期发完整零组合、观察 mixer 回零，记录中保留实际混控输出。thruster_command 是发送的电机命令，不是执行确认或测得推力；方向验收依据实际状态变化。

脉冲进度使用 ROS 时间；wall timer 在暂停时继续检查。ROS 时间不前进时不继续发非零命令，接收超时进入锁存 FAULT，并由 wall timer 有限次补发全零。上游 watchdog 使用 ROS 时间，仿真暂停时不能依赖其计时。

### 11.4 数据结构和内部状态

这些类型放在下述两个 ROS 头文件中，不给数学核心增加 ROS 依赖：

| 类型/成员 | 内容 |
|---|---|
| HippoEffortCommand | surge_effort、torque_effort_B；四个无量纲命令，默认全零 |
| ProbeConfig | frame、通道、幅值、基线/上升/保持/下降/观察时间、幅值上限、工作空间、时效/位移/转角/速度阈值 |
| ActuatorMessagePair | thrust/torque 两条消息，共用时间戳和机体系 frame；不表示同步送达 |
| ProbeTiming | ROS 时间增量、状态 ROS 年龄、steady 接收间隔/时钟停顿时长、时钟倒退标志，由节点计算 |
| ProbeStatus | WAIT_STATE、READY、RUNNING、FINISHED、FAULT；RUNNING 内含基线、脉冲、零输入观察阶段 |
| 节点成员 | latestState_、startState_、t0_、lastRosTime_、lastReceiveSteady_、最近 mixer 输出/接收时刻、有限零补发截止时间、试验序号、阶段/原因 |

WAIT_STATE→READY→显式 start→RUNNING→FINISHED。FINISHED 仅表示输入试验结束。FAULT 锁存，新的有效状态不能自动恢复；reset_fault 清旧状态和时间历史后重新等待消息，不自动 start。

### 11.5 文件、类和函数级接口

以下接口已实现；C++17、详细中文注释、.h/.cpp、两空格 Allman。头文件位于 `rov_control_ros/include/rov_control_ros/`，实现位于该包 `src/`。

| 文件/类 | 函数：输入 → 输出 | 内部状态、调用关系 |
|---|---|---|
| hippo_command.h/.cpp | validateProbeConfig(config)→Status | 纯函数：通道、有限值、时间、幅值、空间、阈值检查；loadConfig 调用 |
| 同上 | samplePulse(elapsed,config)→Result<HippoEffortCommand> | 纯函数：基线零→线性上升→保持→线性下降→零观察；仅填所选通道，结束后始终零；负/非有限时间拒绝 |
| 同上 | makeActuatorMessages(command,stamp,bodyFrame,limit)→Result<ActuatorMessagePair> | 纯函数：检查有限值/frame/幅值；完整赋值；越限拒绝，避免悄悄改变试验幅值；正常输出/归零共用 |
| 同上 | checkProbeState(state,startState,timing,config)→Status | 纯函数：检查时效、时间、边界、相对位移/转角、速度；q/-q 等价，不用欧拉角直接相减处理跨 ±π |
| actuation_probe_node.h/.cpp / ActuationProbeNode | 构造函数、loadConfig() | 读取并固定配置；要求 use_sim_time=true；创建适配器、订阅/发布、Trigger 服务、wall timer，拒绝运行中改参数 |
| 同上 | checkCommandSources()→Status | 检测setpoint/电机话题实际多发布者冲突；不依赖固定mixer名称或订阅数。基线收到全零电机反馈才允许脉冲。图发现有延迟，此检查不是分布式互斥锁 |
| 同上 | onOdometry(msg) | convert 成功才更新快照/接收时间；单帧非法输入丢弃并限频告警，持续无有效状态才由定时器超时归零；FAULT 等显式复位 |
| 同上 | onThrusterCommand(msg) | 保存 mixer 输出和接收时刻，检查有限值/范围；不把输出称为实际推力 |
| 同上 | onStart(request,response) | 仅 READY/FINISHED 且零补发已结束；检查时效、起速、倾斜、唯一命令源；保存初态/t0/试验序号，进入全零基线 |
| 同上 | onTimer() | 检查状态/时钟/图→有新 ROS 时间时采样并发送；基线期确认 mixer 回零；结束归零；FAULT 时仅有限零补发及诊断 |
| 同上 | publishCommand(command,stamp)→Status | 封装并发布两类消息，记录发送值/时间；publish 不表示送达确认；异常结束试验 |
| 同上 | stopOutput(nextStatus,reason) | 放弃非零序列，立即发全零并启动有限 wall 补发，保存原因；故障归零跳过正常脉冲下降段 |
| 同上 | onStop(request,response)、onResetFault(request,response) | stop 调 stopOutput，不能解除 FAULT；reset 等零补发结束后清状态/时间、adapter.reset，回 WAIT_STATE |
| 同上 | publishDiagnostics() | 阶段变化即时、常态降频发布配置/命令/时效/相对运动/原因；rosbag 保留原始话题，不用字符串诊断替代原始状态 |
| probe_main.cpp | main(argc,argv) | init→单线程 spin→正常退出前尽力归零→shutdown；被强杀不能保证退出处理会执行 |
| test/test_hippo_command.cpp | C++ 计算/消息测试 | 已知时间的脉冲值、不同轴、结束全零、ignore 标志、NaN/越限、q/-q、运动/时间异常 |
| test/test_actuation_probe.cpp | C++ ROS 接口测试 | 未 start 无非零输出、有限时长、停止/暂停/过期/坏状态/多源、故障锁存、复位不重启 |
| rov_bringup/launch/actuation_probe.launch | XML：已有仿真时仅启动 probe | 参数 vehicle_name、channel、amplitude、config_file；节点名 actuation_probe，无额外 mixer/姿态节点 |
| rov_bringup/launch/hippo_actuation_probe.launch | XML：include hippo_sim + actuation_probe | 一套仿真和 probe；start_gui 可选；原 B 入口保留 |
| rov_bringup/config/actuation_probe.yaml | 配置初始试验/监测参数 | 只含仿真值，说明每个阈值用途，不写真实设备标定 |

已修改 ROS 包 CMakeLists/package.xml，增加支持库、程序、测试和 ustrov_control_msgs 依赖；C1 不链接姿态控制库。bringup 安装新配置/launch。继续使用 build/batch_b、install-b，目录名不限制新增内容。实际可执行步骤、逐条命令解释及失败记录集中在 README §9。

### 11.6 当前参数与验证方法

以下是经过有限输入试验修订的仿真配置，不是 PD/MPC 增益或真机标定：

- 单次一个通道：先 0，再 0.4；surge/roll/pitch 使用 ±0.6，yaw 使用 ±0.55；默认effort_limit为0.65，可在YAML配置至归一化接口边界1。上述数值是原试验记录，不自动递增到最大命令。
- ROS 时间：全零基线 1 s，上升 0.1 s、保持 0.1 s、下降 0.1 s，随后全零观察 1 s，总计 2.3 s。初次候选保持 0.3 s 导致 pitch/yaw 角速度超限，故缩短；yaw 短脉冲 ±0.6 仍触发转角保护，故降低该轴幅值。保护阈值未放宽；故障/手动停止立即归零。
- wall 周期候选 20 ms；状态 ROS 年龄上限 0.10 s、steady 接收间隔 0.15 s、未来容差 0.05 s、单次正 ROS 增量上限 0.10 s。启动需看到时钟前进；故障零补发 0.5 s wall 后停止发送。接通时根据实测校验阈值，变更说明原因并记录。
- 起始线速度 <0.03 m/s、角速度 <0.10 rad/s、倾斜 <5°；活动期间相对位移 <0.10 m、相对转角 <10°、线速度 <0.20 m/s、角速度 <0.50 rad/s，并位于明确配置的活动盒。浮力导致条件不满足时等待或终止，不能将漂移直接归因于脉冲。
- 正/反输入从满足启动条件的状态开始，必要时重启整套场景；记录基线漂移和沿初始机头的速度/位移、机体系角速度。只有 mixer 消息不计为运动方向通过。
- 测试前核对实际 mixer 参数和加载模型，与源码推导对应；试验期间不热改 mixer。ROS 图检查不能证明混控参数相同。

验证顺序：

1. 构建、C++ 数学/消息/接口测试；先证明无 start 无非零输出、脉冲必结束、错误归零。
2. 独立仿真实例中确认唯一命令源和模型/参数；零输入验证通路与记录。
3. 先 surge，再 roll/pitch/yaw，分别比较 0.4 和 ±0.6 的有限脉冲；监测超限即终止并保留失败记录。
4. 验证 stop、暂停、状态中断、时间倒退、错误 frame、多命令源。零命令后惯性/浮力运动仍可能存在，不能以位置立即静止作为归零判据。
5. rosbag 保存 /clock、odometry、两类 setpoint、thruster_command、probe diagnostics，逐次新建忽略的 log 子目录；正式 C++ 测试源码保留。
6. 交付讲解：改动文件→每周期数据流→构建/测试/启动/服务/记录命令及每个参数含义→实测结果和边界。未实施命令不写成已经可运行。

C1 没有加入死区补偿；后续水平闭环已按 §5.3 对原模型做静态曲线逆映射，并通过实际 Gazebo 验证。它不等于真实推进器标定。MPC 仍需建模实际输入/响应关系；真机需独立状态/执行适配和看门狗。

## 12. 真机迁移与透明水缸视觉历史方案（当前视觉实现见§13，逐电机工具见§12.10）

### 12.1 系统目标与已知条件

当前目标按2026-10-07用户反馈收敛为：硬件与逐电机核验→IMU/压力只读状态→条件允许时小幅角速度闭环→机载视觉状态→固定航向的纵向短程PD→局部运动辨识→一维MPC。完整逐台测力改为可选，不作为首闭环前置；逐步完成标志集中README§11.12。后续可扩大为相对home的XY到点，但当前窄缸不安排任意转向。视觉直接使用真实水缸成像链，其首批仅定位与记录、不启用推进器。MPC仍未实现，不把换状态来源称为完成MPC。

用户确认：Pi 4B、Pixhawk 6C、Ubuntu 24.04对应ROS 2（按Jazzy规划，未读取设备）、深度计接Pixhawk、无DVL。四推进器在侧面且与Hippo相近；未有精确几何和推力曲线。已有HSK USB单目相机，传图正常；用户提供商品规格为500万IMX335、2.8mm、120°、“无畸变”、IP66、2m线，真实投影模型/近焦/帧率/浸水能力未核验，不再直接断言是鱼眼。透明水缸于2026-10-19确认内净长1.35m、宽0.65m，旧0.8m为缸高描述，实际水深仍未知；尺寸限制见§12.8。用户现已选择相机固定在ROV上，按下视/缸底标签设计。

### 12.2 当前代码能复用到哪一步

| 模块 | 已有事实 | 迁移工作 |
|---|---|---|
| LinePathPlanner / QuinticTrajectory / HomeFrame | C++几何、时间律、软件原点已完成 | 保留算法，重设实际空间与运动限制；home只在定位有效后建立 |
| PlanarTracker | 前向力、姿态力矩，横向误差通过转向修正 | 首轮真机另设计固定航向、有符号纵向参考的归一化指令控制器；原类保留仿真及未来物理控制参考，不能将其N级输出直接当电机指令 |
| HippoAllocator | 固定Hippo安装几何、反作用力矩与推力曲线 | 原仿真类保留；首轮真机另设计经验混控，核验真实通道/方向/组合响应/饱和。准确N/N·m分配和逐台测力作为后续可选路线 |
| PointTrackingNode | 当前loadConfig强制use_sim_time=true，状态来自仿真Odometry | 不删除保护来冒充迁移；另建真机入口，复用计算层，补定位健康和解锁握手 |
| USTROV PX4 bridge | ActuatorControls→ActuatorMotors，显式arm/stop、prestream、命令超时、通道映射，direct_actuator=true | 校验固件/px4_msgs、实际PWM输出功能、可逆ESC和未装通道；避免叠加两次电机符号 |
| USTROV sensor bridge | SensorCombined FRD→FLU；SensorBaro压力转发；启动时估计时间偏移 | 确认外部水压计驱动/实例/device_id和时间对齐，现有代码未按device_id筛选 |
| USTROV C++ EKF | SetImuData/SetBaroData/SetVisionData及融合代码和可链接ekf库 | 先回放审核，再包装统一Odometry；补同一时刻的状态/协方差及健康契约 |
| Hippo visual_localization | 上游AprilTag36h11，Python视觉EKF、C++PX4 bridge；本地无该包 | 借鉴标签地图与外参变换，采用C++检测/几何；不原样复制Python滤波和桥 |

证据范围：USTROV core README记载Armed/Offboard与停止命令后约318ms上锁，本轮仅阅读，未现场复测。Gazebo已有结果是真值闭环。`Estimator::PublishPose()`协方差仍为零占位，`OnImuWatchdog()`复位TODO、`UpdateDeadreckoningStatus()`空实现；不能凭节点有输出就认定定位健康。`PublishState()`取延迟融合状态而打当前IMU时间，不能与当前速度/姿态任意拼接。

当前本地point_tracking.yaml已含速度0.8m/s和加速度0.6m/s²等用户调参，全部仍为仿真配置；真机不直接加载。参数已支持部分运行时更新，不能继续沿用早先“一律不支持热改”的描述。

### 12.3 两种相机布置与建议

| 项目 | 机载下视，缸底固定标签 | 缸外固定，机器人携带标签 |
|---|---|---|
| 必须固定的几何 | 各标签在map中的位置/方向；相机到机体外参 | 相机在map中的外参；标签板到机体外参 |
| 工程代价 | 相机防水窗口、安装/线缆；近底视场和可见标签覆盖 | 刚性支架，隔缸壁标定；机体转动时避免标签被遮挡 |
| 对当前USB相机 | 需确认防水；完整湿光路标定 | 可先不改防水，验证定位；仍存在空气/玻璃/水折射 |
| 迁移价值 | 接近后续机载定位，限于有标签覆盖区域 | 适合室内控制试验，依赖外部设施/通信 |

2026-10-06用户已选择机载相机，替代此前缸外优先的试验建议。后续围绕刚性下视安装、最终防水窗口、缸底已知标签地图开展只读定位验收。缸外布置仅保留为比较资料，不是当前首阶段任务。用于反馈的同一视觉输出不算独立真值。

### 12.4 相机模型、标签与坐标契约

1. 先核相机输出是原始图还是内部矫正图，固定分辨率/焦距/曝光，保持Image与CameraInfo一致。“120°/无畸变”不是镜头模型证明；按标定和独立误差检验选择针孔加畸变或fisheye模型。若采用fisheye，先生成合适视场的虚拟针孔图，再检测/PnP；虚拟K与零畸变供后级使用，不能将原鱼眼D套给普通针孔PnP。去畸变映射表初始化时缓存。
2. 使用与实物一致的AprilTag36h11字典；若换ArUco则配置对应字典，不能混用。测量实际标签边长，按10-19用户选择直接固定到缸底，保持标签平整、不移位和清晰白边；不要求额外底板。多标签几何可提高覆盖与冗余，但不是免除平面位姿歧义/折射的保证。
3. 确认最终空气/窗口/水光路后湿标定，并用不同位置/高度/姿态的已知位移独立验证。鱼眼畸变校正不能消除平面窗口折射；若近似模型在所需区域失败，先缩小视场/工作区域或进一步采用折射模型，不能调控制增益掩盖系统定位偏差。
4. 坐标约定：W为水缸固定map、Z向上（建议水面为z=0，缸底为-H），B为机体FLU，C为光学系右/下/前。T_AB将B坐标变换到A。

机载：已知T_WM和T_BC，图像得到T_CM，计算 `T_WB=T_WM*inverse(T_CM)*inverse(T_BC)`。

缸外：已知T_WC和T_BM，图像得到T_CM，计算 `T_WB=T_WC*T_CM*inverse(T_BM)`。

单目尺度来自实测标签尺寸/地图。home再由有效T_WB固定建立；不把相机原点、标签原点和home混为一谈。深度零点与map的高度基准对齐，补压力传感器相对base_link的杆臂；只改frame字符串无效。

### 12.5 规划中的数据流与时序

~~~text
相机Image + CameraInfo → 按实际镜头模型校正 → 标签检测/已知几何PnP → 质量门控
    → vision_pose(map中的base_link，采集时刻、协方差) + 视觉健康
Pixhawk IMU → USTROV sensor bridge → imu(FLU、rad/s、m/s²)
已确认的水压实例 → pressure(Pa) → 水面零点/杆臂 → 深度约束
    → C++融合状态（候选复用USTROV ekf，经回放审核）
    → Odometry + StateHealth → StateAdapter → RobotState
goal(home长轴) → 有符号纵向参考/五次时间律 → 纵向PD(后换MPC) + 航向控制
    → 无量纲纵向/偏航指令 → 经核验的经验混控 → 执行许可与限幅
    → 唯一thruster_command → USTROV actuator bridge → DDS → PX4 → ESC
~~~

所有传感器输入、观测/拒绝原因、状态健康、参考、无量纲请求、实际发送电机数组、限幅标记、PX4状态及延迟记录到rosbag。只有以后启用物理分配模型时才记录其估计可达力，不能把无量纲输入标作牛顿。相机处理独立进程，最新帧优先、队列有界；状态估计保留采样时间，控制节点定时计算。初始目标视觉约20Hz、控制50Hz，均需Pi实测P95/最坏延迟再定；频率是目标不是已达到的结果。归一化控制/混控的新接口须在实施前补完整函数级设计，下面旧物理路线表不能直接当作该批已确认设计。

真机use_sim_time=false；控制dt用单调时钟，观测保留源时间并统一时间基准。缸外PC相机与Pi分机时须核验时钟同步和网络延迟；同机处理也不能以处理结束时间冒充曝光时间。视觉丢失时允许估计器短时预测，但StateHealth必须降级并由控制停止；不得不断重打时间戳把旧观测伪装成新定位。

### 12.6 暂定文件与函数级接口（均未创建）

本节保留整体真机分层；2026-10-07首批机载视觉的具体实施范围、文件、回调及验收以§13为准，融合与执行入口仍属后续批次。

自研C++遵循现有.h/.cpp中文注释风格。新增一个`rov_localization`包隔离OpenCV/相机依赖；控制数学仍在core，运行入口在ros，配置启动在bringup。以下每个.h/.cpp成对，main仅init/spin/shutdown。

| 文件/类 | 函数与输入→输出 | 内部状态与调用关系 |
|---|---|---|
| localization/camera_geometry.h/.cpp，CameraGeometry | configure(CameraInfo,输出视场)→校正配置；rectify(Image)→图像和虚拟K | 保存标定版本/校正映射；标定或分辨率变化使旧结果失效 |
| localization/fiducial_localizer.h/.cpp，FiducialLocalizer | loadGeometry(标签尺寸/地图或机体标签外参)；detect(图像)→ID/角点；estimateBodyPose(角点,K,外参)→PoseObservation；checkQuality(观测)→通过/原因 | 保存固定几何和上一有效观测；PnP正深度、重投影、跳变/歧义检查；拒绝帧不能刷新last_valid |
| localization/fiducial_localization_node.h/.cpp | onCameraInfo缓存模型；onImage→rectify/detect/estimate/check→publishPose/publishHealth | 相机回调为唯一视觉状态写入者；只发观测，不做二次惯导融合 |
| localization/real_state_node.h/.cpp，RealStateNode | onImu→SetImuData/Update；onPressure→校零/SetBaroData；onVision→门控/SetVisionData；makeOdometry→统一时刻的p/q/v/omega；evaluateHealth；reset | 候选持有已有Ekf库；保存源时间、初始标定、有效观测年龄/质量。输出v_B=R_WBᵀv_W，omega_B使用时间对齐且正确去偏的IMU |
| core/tracking/thruster_allocator.h/.cpp，ThrusterAllocator（后续可选物理路线） | configure(r_i,d_i,曲线,限幅)→秩/可达轴报告；allocate(物理力旋量)→各电机N/指令/估计可达力及残差 | 首轮不实施；物理精度确有需要时再标定与设计，不能把请求或模型估计冒充实测 |
| ros/hardware_tracking_node.h/.cpp，HardwareTrackingNode（需按新主线细化） | onOdometry/onHealth缓存；onGoal→有符号参考；onEnable请求零预流与bridge arm；onPx4Status确认模式；onTimer→health→归一化控制→经验混控→publish；onStop归零/请求上锁 | 独立真机任务/执行许可状态；单线程executor序列化。唯一thruster_command发布者，未ARMED+Offboard/定位有效前只允许零预流；重连不自动续跑；不能直接复用原PlanarTracker的N级输出 |
| bringup/config/{camera,tank_tags,camera_extrinsics,real_vehicle,real_tracking}.yaml | 相机模型、标签几何、外参、真实推进器/控制配置 | 记录测量来源/单位；实测配置与Hippo配置分开，不提前填假标定 |
| bringup/launch/{real_sensors,vision_localization,real_state_preview,real_point_tracking}.launch | 纯XML：只读传感器→视觉→状态预览→真机控制逐级启动 | 首批只实现到只读定位；真机控制入口需后续确认。不可include默认core.launch同时又启动自己的分配器，因为前者还会启动原mixer |

拟用数据结构：PoseObservation保存stamp、T_WB、6×6测量协方差、标签数/重投影误差/拒绝原因；StateHealth保存初始化、最近有效视觉/压力/IMU时间、协方差/融合拒绝、时间重置和可控制轴。配置只读标定项，运行增益更新策略另批明确。

USTROV EKF存在延迟输出与协方差导出问题，包装不是自动修复：先用真实录包验证时间、静态漂移、坐标、初始化/丢标行为，补所需接口；若须改上游库，另提最小补丁或替代估计器设计并确认，不本轮私自改子模块。初版优先选择树莓派侧一条融合链；是否改用PX4 EKF融合视觉要等水压支持和固件版本确认，不同时堆两套滤波且把相关输出当独立观测。

### 12.7 水缸实验分阶段验收

1. **只读硬件核验**：读取OS/ROS/固件与DDS版本、IMU/压力设备。使水压探头产生已知10cm浸深差，淡水应约增加981Pa；检查device_id、单位和压力实例。这不要求移动整个未验密封的机器人，也不启动电机。
2. **机载相机定位台**：相机刚性安装且暂不启用推进器，缸底固定标签，水缸外贴尺和固定参考点。先空气后最终湿光路；独立记录已知5/10/20cm位移与旋转、中心/边缘和不同高度，统计尺度/静态抖动/延迟/丢标。具体距离受水缸尺寸限制；校准点和验证点分开。
3. **无动力整机状态**：手动平移/转动、改变深度，比较视觉与融合Odometry。主动遮挡标签/断图验证健康降级；启动/重启不能先用未初始化零位姿建立home。录包回放不发布执行命令。
4. **推进器核验与经验混控**：先断动力验证输出通道/解锁/断链，再用水中固定的单推进器短脉冲确认方向、零点、大致启动死区和停止。核验小幅组合响应及其他轴耦合；不要求先测牛顿级曲线，不假定Hippo的roll反作用力矩系数适配。
5. **受限首闭环**：先依据实际偏航权限、IMU质量和姿态/浮力条件做小幅机体z角速度PI；视觉有效后做固定航向纵向短程PD，不直接扩大到任意XY。没有Fz权限时，深度计只观测，不能声称定深。运动限幅按实际响应/净空/定位误差决定，不能直接复制当前仿真0.8m/s。标签丢失/时间异常/断通信时的停止策略须实测；零推力不等于立刻静止或定深。以上条目按验证对象分组，实际优先顺序以README§11.12为准。

水缸中心点活动范围需要扣除机体包络、转弯扫掠、定位误差和停止距离。建议先关注几厘米到十几厘米的位移，但尺寸/制动能力未知前不冻结数值。外部同源视觉只是反馈；后续定量控制评价使用独立标尺定位工装或独立标定的第二观测通道。缆绳张力和池壁回流应记入试验条件。

本轮只读核查与设计记录，没有新增实现/测试脚本，没有改USTROV，没有连接/解锁真机，也没有新的运行验证结果。

### 12.8 水缸尺寸对第一阶段的约束（2026-10-06补充）

2026-10-19用户确认水缸内净长1.35m、宽0.65m，替代此前1.5×0.5m的长宽估计；旧0.8m为缸高描述，实际水深仍需另测。以下是基于旧机体约0.4×0.3m的条件估算，不作为当前真机净空验收：

- 长轴对齐且居中时，按0.65m净宽与0.3m机宽估算，左右各约0.175m，尚未扣推进器突出、标签、线缆和定位误差。
- 矩形机体偏航角为theta时，横向包络为 `0.4*abs(sin(theta))+0.3*abs(cos(theta))`。45°时约0.495m，最大值0.5m；在0.65m缸宽内若中心固定，最大包络时理论上两侧各约0.075m。不再沿用旧0.5m缸宽下“完整掉头几乎没有余量”的结论；也不据此宣称实际掉头已可行。实际圆筒/推进器构型应测真实包络，不能把这个矩形近似当已测几何。
- 当前首阶段按用户选择采用机载下视、缸底固定标签；手动沿长轴移动，先验证5/10cm等已知位移。应检查最低离底高度时的近焦、校正后可见范围、窗口折射和姿态歧义。此前缸外优先建议已被替代；下视安装不消除水缸宽度与转向包络限制。
- 首轮控制目标收窄为纵向低速短程和小角度航向修正，距离/限幅待实测；不直接安排斜向/身后目标或原地180°转向。
- 现有`PlanarTracker::update()`在制动后以`atan2(delta.y(),delta.x())`设置航向并进入TURNING。虽然允许负Fx制动，仍不等同固定航向倒车规划。若要长轴往返，需要另设计有符号纵向参考、倒推曲线/控制和横向越界终止；不得直接发布负home-X验证倒退。继续遵循先函数设计、确认后编码。
- 侧壁间距小，壁面/回流影响需记录；这里测得的动力学参数不能直接作为开阔水域参数。没有Fz权限时，水深测量不能保证保持视野或不触底，浮力/姿态稳定需先确认。

本次只更新场地事实和规划，没有更改控制器或运动参数。

### 12.9 用户指定论文代码、标签制作与标定（2026-10-06补充，未实施）

用户参考IEEE文献9341051，题名为Towards Micro Robot Hydrobatics: Vision-based Guidance, Navigation, and Control for Agile Underwater Vehicles in Confined Environments，IROS2020。本次只取得官方出版/会议元信息，未读论文全文；以下实现判断来自实际读取的[作者代码](https://github.com/DanielDuecker/microAUV-localization)，不据论文摘要推断性能。

- 旧代码是catkin/rospy，`start_localization.launch`串联usb_cam→image_proc→apriltag_ros→ekf_node.py→MAVROS，字典配置在外部apriltag_ros包，不能从此仓库冻结其family。
- `calibration_tags.py::callback_april()`保存相机看到的标签位置；`callback_gantry()`结合龙门架位置及固定旋转累积世界标签坐标；结束后写CSV。它不是镜头内参标定，作者的calibration_tank.csv不能用于本水缸。
- `ekf_node.py::callback()`取标签相对位移的范数作为距离观测，并含1.05/1.1经验尺度系数；`ekf_class.py`状态为[x,y,z,机体前向速率]，姿态由另一路更新、角速度用于预测，输出姿态存在仅yaw构造。不能把它称为通用六自由度VIO或直接照搬经验参数。
- 当前工程采用已知多标签角点的几何位姿观测→独立融合状态。使用实物AprilTag36h11；生成/检测/尺寸约定必须一致。2026-10-21明确使用现有16张缸底标签兼作内参标定目标，不再要求独立ChArUco/棋盘格；原棋盘格命令已撤回，C++标定采样/几何配对适配待实现。

三类标定必须区分：

| 标定 | 产出 | 工具/方法 |
|---|---|---|
| 相机内参及畸变 | K(3×3，焦距/主点为像素)、D、图像尺寸、模型名 | 复用OpenCV C++ camera_calibration / interactive calibration / ChArUco示例；若确属fisheye，调用其专用标定与校正API。发行版未必安装示例可执行文件，实施时核版本与构建 |
| 相机相对机体 | T_BC(平移m、旋转) | 测量刚性安装外参，再用已知姿态/位置工装复核；相机内参软件不会自动给出该外参 |
| 固定标签地图 | ID、标签尺寸m、各角点W坐标或T_WM | 直接固定在缸底并实测几何，定义W为沿缸长/缸宽/Z向上；压力零点另做高度变换。无需作者龙门架或额外底板即可建立初版地图 |

先固定最终窗口、分辨率、焦距/数字裁切；空气中验证工具链，再在最终水中光路采集不同位置、倾角、距离的标定图像，不能只平行平移一张板。湿标定为工程近似，平面折射不一定能由单一K/D精确描述。用未参与拟合的已知位移、中心/边缘和不同高度验收；RMS重投影误差小不等于水下尺度准确。

水缸板的初始试样可选8cm边长、不同ID的标签，先少量测试，再根据实际离底高度/可用像素布成两排长条地图。例：2×8个、ID0～15、中心间距14cm，黑色图案包络约1.06×0.22m；每片四周各留1cm白边后，100×100mm成品整体排列包络为1.08×0.24m。16个是可放入水缸的草案，不是通过全域可见性计算得到的最少数量；此前6个是初测样品，可纳入最终地图。黑色外边长作为所选AprilTag36h11检测尺寸时须和检测库定义一致，外部白边不混入尺寸；打印关闭缩放、实测尺寸、防反光并保持平整。IP66不能证明长期浸水能力，须明确壳体/窗口/出线密封；商品“250–6000mm”不作为镜头焦距，近焦能力需实测。

首个可运行视觉交付只到Image/CameraInfo→标签角点→T_WB及质量，不接电机。沿用§12.6的CameraGeometry/FiducialLocalizer/Node设计，标定计算调用现成C++库，不另写一套优化器。

### 12.10 树莓派逐电机开环：有限脉冲实现（2026-10-07）

现有链为`ActuatorControls.control[8] → Px4ActuatorBridge::OnThrusterCommand → 50Hz OnOutputTimer → PublishMotorOutput → /fmu/in/actuator_motors → XRCE-DDS → PX4 → 已配置电机输出 → ESC`。开环不需要相机、DVL、Odometry或路径跟踪器；桥本身仍依赖VehicleStatus、显式arm和命令新鲜度。

- 输入是无量纲[-1,1]，不是N、RPM或PWM微秒。`control[0]`仅在当前映射下对应PX4逻辑Motor1；物理PWM口还取决于PX4输出功能。`motor_input_indices[motor]`选择输入，`motor_signs[motor]`再乘符号。8槽不代表有8台推进器。
- 默认配置：输出50Hz，命令300ms未更新触发上锁，预流1200ms。OnThrusterCommand按接收now()计新鲜度，不用header.stamp；拒绝NaN/Inf并裁剪有限值至[-1,1]。输入字段可省header；8元素数组保留。
- `OnArmService()`先检查并进入PRESTREAM，返回success只表示接受流程。桥持续发零→请求Offboard→等待实际Offboard→请求Arm→等待实际Armed→ACTIVE才转发非零。`direct_actuator=true`意味着不自动提供PX4姿态/深度内环。
- `OnStopService()`切DISARMING，全部输出NaN并请求普通Disarm；源码输入层拒绝NaN，不能由上游直接发NaN模拟停止。零指令的实际中位输出、负向命令均需可逆ESC及PX4配置匹配。
- 原`core.launch.py`还启动mixer，会成为thruster_command的另一个源，不能与逐电机发布者并用。使用桥单节点或仅硬件桥的外部launch；新增自有启动仍XML .launch。仿真C1的actuation_probe是Fx/力矩输入通路，不直接复用为真机单电机试验。
- 串口/波特率尚未核验；core.launch默认/dev/fcu_data、921600，而core README示例/dev/ttyPX4、115200，不能把任一当用户已确认接线。固件px4_msgs、VehicleStatus的_v1后缀、消息DDS暴露、四台实际输出/方向/ESC模式逐项只读核实后，再断动力核对解锁与输出。

2026-10-07用户确认函数设计并要求执行，已按下表增加C++有限脉冲节点，避免手工切换publisher造成300ms断流；复用原PX4桥，不修改子模块。视觉实现仍待后续。

| 新增文件 | 类/函数、输入输出与状态 |
|---|---|
| rov_control_ros/include/rov_control_ros/motor_probe_node.h、src/motor_probe_node.cpp | MotorProbeNode；loadConfig()校验启动参数；makeCommand(config,elapsed)纯计算8维梯形脉冲；onPx4Status()缓存模式/解锁；onBridgeOutput()记录实际桥输出及全NaN帧；onStart()请求已有bridge arm；onArmReply()只表示服务接受；onTimer()在PX4 Armed/Offboard与新鲜非全NaN桥输出齐备后进入RUNNING计脉冲；onStop()/beginStop()/requestBridgeStop()归零并异步上锁。阶段、配置、消息缓存归本节点的单线程回调修改 |
| rov_control_ros/src/motor_probe_main.cpp | rclcpp init/spin/shutdown；单线程executor，状态仅由上述串行回调修改；启动默认IDLE不解锁，不自动重试非零脉冲 |
| rov_bringup/config/motor_probe.yaml | ramp_s/hold_s/output_rate_hz/arm_timeout_s/bridge_output_timeout_s及服务名；channel/amplitude由launch传入，幅值缺省0。参数启动只读，改试验设置时先结束并重启；不填猜测的真机方向 |
| rov_bringup/launch/motor_probe.launch | XML，启动唯一probe与已有bridge可执行程序，start_bridge=false可复用已有实例；不启动原core.launch中的mixer或额外传感器节点。Agent另按实际串口配置启动，不猜波特率。支持DDS前缀、状态话题及bridge_config_file |
| rov_control_ros/test/test_motor_probe.cpp | 正式C++测试：纯波形边界；模拟PX4状态/VehicleCommand响应，启动实际USTROV桥程序，检查预流/拒绝解锁/有限脉冲/停止/冲突/断流。隔离域124、localhost，不用Agent或真实飞控 |

运行阶段为IDLE→ARMING→RUNNING→STOPPING→FINISHED/FAULT。每周期输入PX4状态快照、桥输出时效、配置与单调时间，输出8维command与diagnostics；原始输入/桥输出/VehicleCommand/VehicleStatus通过rosbag关联。图发现约5Hz检查唯一命令源，不能代替跨进程锁；输出约50Hz。桥内部状态没有发布接口，因此不声称读取到了它的ACTIVE枚举；以arm服务接受、PX4 Armed/Offboard和连续有效桥输出建立运行条件。桥可能还需一个tick进入ACTIVE，首个脉冲采样为零。

STOPPING取得stop接受、停止请求之后的全NaN桥输出和PX4已上锁状态后才进入FINISHED或FAULT；没有确认则继续零输入/每秒重试stop。FINISHED可显式start新试验；FAULT需检查并重启。结束后出现迟到的Armed状态会再次请求stop，不自动恢复脉冲。停止确认只代表协议观察，不能证明电机机械静止。Ctrl+C/SIGTERM在ROS仍有效时最多继续spin两秒；强杀则由原桥300ms命令看门狗和PX4失联策略处理，实际固件仍待验收。

CMake选项ROV_BUILD_PX4_MOTOR_PROBE默认OFF，显式ON才要求px4_msgs并编译硬件工具，避免原仿真环境被硬件依赖阻塞。运行参数采用启动只读策略，区别于原point_tracking的动态参数；不混用两者调参方法。所有回调串行；异步服务future不在executor中同步等待，退出/重试清理挂起请求。

验证顺序：纯C++波形/ROS与实际桥协议测试→真机断动力验链→水中固定推进器短脉冲、方向/死区→按README§11.12接状态和简单闭环。测力装置标定正反推力改为物理精度确有需要时的可选工作。本批实际编译/运行证据和可执行步骤集中于README§11；没有真机接入、PWM/ESC和水动力验证。原仿真C1/到点实现保持独立入口。

## 13. 机载视觉定位实施计划（分批实施：标定/只读ROS已完成，机体状态与闭环待后续）

### 13.1 目标、硬件与完成边界

用户选择相机直接浸水，预计镜头离底20～50cm。首批目标：在固定标签覆盖区域，用真实图像输出机体在固定map中的位置/姿态，附采集时间和观测质量；在无动力整机移动时完成独立尺量验证。只有这一目标通过，才进入IMU/压力融合和后续控制。

尚需准备或确认：

| 项目 | 用途与当前条件 |
|---|---|
| 相机浸水能力或浸水外壳 | 当前仅用户提供IP66规格；需允许浸深、持续时间和线缆出口密封依据。离底20～50cm不是相机距水面的浸深。若需加外壳，最终窗口一起标定 |
| 刚性下视支架、线缆固定 | 相机相对base_link位姿固定，线缆不进入视野；固定后量T_BC，不在运行中挪动 |
| 已知尺寸的标定几何 | 10-21用户明确只有16张AprilTag，直接使用缸底固定标签；测真实ID、码边长、相对位置/有序角点，不要求新增棋盘格或承载板。同一物理目标可同时服务内参标定和地图定位，但求解输入/用途不同 |
| 固定标签及缸底安装 | 包装36h11、码80mm/外100mm、ID0～16；直接贴缸底，不要求额外底板。用户报告空气中10cm图像可见，尚未检测或湿验证；按实际运行最低高度、倾角和轨迹交接处验收后冻结布局，行列间距可以不同 |
| 标尺/直角尺、位置挡块或简易刚性导向工装 | 测安装外参和地图，提供已知位移与角度核验。需控制倾斜/偏摆，不能把手持尺读数当高精度运动捕捉真值 |
| 照明、Pi供电/散热/已有有线通信 | 先使用实验室现有条件；反光/拖影或欠压/过热时针对性改善，不预先采购GPU、DVL或第二相机 |

20、35、50cm作为光学检查点，不保证在50cm离底时整个ROV仍能在0.8m缸高内完全浸没；实际水深、相机位置与机体包络要一起测量。纯视觉定位使用相机和已知标签即可，Pixhawk/IMU/压力在后续融合批次接入。

### 13.2 软件复用与分批交付

采集复用ROS2 `usb_cam`；AprilTag编码检测复用官方原生库，在自研C++类中调用；标定、去畸变与PnP复用OpenCV。自研部分负责参数/地图/坐标变换/质量和ROS输出。先在Linux PC处理录包验证，再在Pi原生Ubuntu/Jazzy构建部署并测负载；WSL用于编译与回放，不把USB设备透传作为首个相机接入前置条件。后续上Pi保持同样接口和标定模式，重新测性能。

| 阶段 | 工作与产出 | 进入下一阶段的依据 |
|---|---|---|
| V0 采集核验 | 枚举设备/输出格式/实际帧率、固定一种模式、记录分辨率与曝光策略；20cm近焦检查。依赖版本按实际Jazzy环境固定 | 连续图像、无持续积压，图案清晰；相机物理安装/浸水条件确定 |
| V1 内参标定 | 10-21已实现§13.10离线适配；lab真实录像已得1280×720候选K/D，ID16、47拟合/13留出，RMS=1.476898/2.213650px，用户本次留出门槛2.3px；详README§13.10 | 候选参数已生成，图像检查不替代独立位移；地图/T_BC/在线链未验收，重新安装窗口/调焦/裁切重核 |
| V2 地图与外参 | 固定并测量ID/边长/方向/中心或角点；量相机T_BC；建立与压力参考一致的map | 实际尺寸有记录，所有ID唯一；X/Y/Z和旋转方向可手动验证 |
| V3 几何定位 | 实现CameraGeometry/TagMap/FiducialLocalizer/ROS节点与XML启动；先静态/手动移动的空气图像回放 | 检测ID、角点对应及T_WB正确；单位/外参逆变换与异常帧处理测试通过 |
| V4 湿光路与整机验收 | 20/35/50cm、中心/边缘、短程平移、小角度转动；遮挡/断图/重连；Pi运行录包 | 报告误差、抖动、有效率/最长丢标、延迟与CPU/温度；圈定实际可用区域 |
| V5 状态融合设计与实施 | 在真实录包上核验已有USTROV EKF，设计状态输出/协方差/健康与时间契约；输出统一Odometry | 位置、姿态、速度同一时刻，丢标可识别、速度经独立检查，才供真实控制入口使用 |

V0～V4为拟确认的首批视觉实现范围；V5在真实观测具备后细化和确认。标定优化使用官方工具，不另写优化器。未标定时可以检测ID/显示角点，但不得发布冒充米制定位的有效机体位姿。

### 13.3 坐标、接口与数据流

沿用§12.4：W为固定水缸map，X沿缸长、Y沿缸宽且与Z组成右手系，Z向上，不强行对应地理东/北；以建立地图时的水面高度作z=0，标签板z=-H，H需实测并记录参考水位。B为uuv00/base_link，FLU；C为uuv00/camera_optical_frame，右/下/前。长度m、图像坐标px、内部角度rad。

多标签PnP输入世界角点P_W与图像点u,v，求解的T_CW将世界点变到相机系，因此 `T_WB=inverse(T_CW)*inverse(T_BC)`。先核已知合成几何及角点顺序，再接真实图像；不能直接把PnP的tvec当机体世界位置。标签全部共面时使用适用平面多点的方法并检查候选解；四点正方形专用IPPE_SQUARE不能直接用于整张多标签地图。

~~~text
usb_cam：Image + 同步CameraInfo
  → CameraGeometry::configure/rectify：校正灰度图 + K_rect
  → FiducialLocalizer::detect：AprilTag ID + 四角像素
  → TagMap::collectWorldCorners：对应的已知世界角点
  → FiducialLocalizer::estimateBodyPose：多点PnP → T_CW → T_WB
  → checkQuality：匹配/重投影/正深度/歧义/跳变与图像年龄
  → PoseWithCovarianceStamped + Diagnostics + 可选叠加图/RViz地图
  → rosbag：输入、输出、观测拒绝原因和耗时
~~~

| 拟定话题 | 类型与语义 |
|---|---|
| /uuv00/camera/image_raw、camera_info | sensor_msgs/Image、CameraInfo；同一图像模式与时间，K/D对应输入图；未标定标明缺失 |
| /uuv00/vision_pose | geometry_msgs/PoseWithCovarianceStamped；header.frame_id=map，内容固定为base_link位姿，stamp继承图像时间。无child_frame_id，因此该约定写入接口文档 |
| /uuv00/vision/diagnostics | diagnostic_msgs/DiagnosticArray；初始化/有效/丢标/歧义原因、有效ID数、像素误差、处理耗时、最后有效图像年龄 |
| /uuv00/vision/debug_image、tag_map | sensor_msgs/Image、visualization_msgs/MarkerArray；调试图按需低频，地图供RViz查看 |

视觉不发布速度为零的Odometry；后续融合入口输出的Odometry必须满足当前StateAdapter：map中的pose、机体系linear/angular twist。第一批只发布Pose及显示数据，后续由唯一融合节点拥有map→base_link动态TF，避免多源TF冲突。

PoseObservation包含stamp_ns、p_W[3]、q_WB[4]、covariance[6×6]、tag_count、reprojection_error_px、processing_ms、valid/reason及协方差来源标记。TagGeometry保存ID、边长m、四角P_W；CameraModel保存model、image_size、K/D及输出K_rect。ROS协方差平移单位m²、角度rad²；前期用保守可配置观测噪声并标记为假设，结合独立湿光路误差修订，不能写全零并宣称高精度，也不能只用重投影残差代表水下系统偏差。

### 13.4 在线视觉候选文件、函数与状态所有权（离线子集见§13.10）

2026-10-21复用范围澄清：下表是功能分层候选，不代表这些功能都应重写。用户要求基于Hippo/USTROV增量开发，先核上游可复用组件，再落地缺口。本地USTROV b1208e5有include外部visual_localization的launch入口，但其源码包不在该工作区；Hippo官方文档已提供image_decoder/rectifier/apriltag_node/vision_ekf链和calibration.launch.py。上游标定launch包装标准ROS棋盘格标定器，不能直接用于现有AprilTag录像。后续在线图像/检测优先使用匹配版本的现成组件，位姿/质量/融合仅在坐标、接口或C++要求确有缺口时补；不并行运行两套检测器，也不将离线工具存在作为整套视觉自研的理由。

`rov_localization`为单独ament_cmake包：库使用C++/OpenCV/Eigen/AprilTag，ROS节点使用rclcpp/cv_bridge/image_transport；控制核心不引入图像依赖。所有自研源码沿用.h/.cpp、详细中文注释及现有clang-format。

| 文件（位于ROV_Control/src） | 类/函数及输入→输出 | 持有状态/调用关系 |
|---|---|---|
| rov_localization/include/rov_localization/vision_types.h | CameraModel、TagGeometry、TagDetection、PoseObservation；明确像素/米/旋转/协方差约定 | 纯数据，无ROS订阅和时钟 |
| rov_localization/include/rov_localization/camera_geometry.h、src/camera_geometry.cpp | CameraGeometry::configure(CameraModel)生成映射；rectify(image)返回灰度校正图/K_rect | 缓存不可变模型和映射；针孔/fisheye分支按真实标定配置。更换图像模式需重新配置，不每帧重建 |
| rov_localization/include/rov_localization/tag_map.h、src/tag_map.cpp | TagMap::loadYaml(path)加载/校验；collectWorldCorners(detections)返回配对P_W/像素及ID | 持有只读ID到四角的映射；统一AprilTag角点编号，未知/重复ID和坏几何不用于位姿 |
| rov_localization/include/rov_localization/fiducial_localizer.h、src/fiducial_localizer.cpp（按上游缺口决定新增范围） | 候选configure/detect/estimateBodyPose/checkQuality/reset职责；先评估Hippo现有图像/检测输出能否直接使用，必要时只适配地图/坐标/质量接口 | 在线检测来源唯一；可消费现成检测结果，或在确需原图四角时复用库，不能同时重复检测。上一接受观测仅成功时更新；时间倒退/长丢标清历史 |
| rov_localization/include/rov_localization/fiducial_localization_node.h、src/fiducial_localization_node.cpp | loadConfig()；onCameraFrame(Image,CameraInfo)同步输入→校正→检测→求解→门控；publishPose()；publishDiagnostics()；publishDebug()/publishMap()；onDiagnosticsTimer()检查断图 | 节点持有上述类和计数/时间，单线程executor串行修改；错误帧只输出原因，只有有效解发布新pose |
| rov_localization/src/localization_main.cpp | init→构造→spin→shutdown | 不再封装算法；相机驱动和定位各为独立进程 |
| rov_localization/CMakeLists.txt、package.xml | 构建/依赖/安装、正式测试入口 | 显式依赖版本，不把机器上的隐式依赖当可复现环境 |
| rov_localization/test/test_fiducial_geometry.cpp、test_localization_interfaces.cpp | 已知位姿投影/角点顺序/外参逆变换；帧和标定不匹配、断图/乱序、重放后输出 | 正式C++验证，测试几何不等于水下视觉仿真或硬件精度验收；真实图像另走录包回放 |
| rov_bringup/config/camera.yaml、camera_calibration.yaml | 设备/输出模式；测得的模型/K/D/图像尺寸 | 正式标定文件待数据产生，不提前填写假K/D。来源、日期、窗口/输出模式写入配置注释 |
| rov_bringup/config/tank_tags.yaml、camera_extrinsics.yaml、vision_localization.yaml | 标签ID/实际几何；T_BC；检测/质量/调试开关 | 标定几何启动只读；阈值来自试验选择，参数入口检查，避免每帧反复校验固定配置 |
| rov_bringup/launch/camera.launch、vision_localization.launch；rviz/vision_localization.rviz | XML启动现成采集器和自研定位、只读显示，参数按车辆名组织 | 不启动fake_vision、fake_state_estimator或执行器发布者；避免真/假位姿同名混合 |

直接调用AprilTag原生库的原因是需要四角像素统一参与地图PnP；不自己写标签解码，也不同时再启动apriltag_ros重复检测。官方apriltag_ros保留为接口/对照参考。最初允许单标签检测/求解检查，多标签作为覆盖目标；有效位姿需通过平面歧义检查，不能认为看见两张共面标签就自动消除歧义。最少标签数、重投影阈值等通过初测确定和记录，不把任意经验值伪装理论条件。

### 13.5 运行时、时间与初始化

图像到达触发计算，不用50Hz定时器重复处理旧图。输入使用同步图像/CameraInfo，队列有界、最新帧优先；过载时丢旧帧并报告年龄，不累积长延迟。CameraModel在首个有效Info到来时建立；尺寸/模型与配置不符时停止有效pose输出，显式修正后重启。

初始状态WAIT_CAMERA/CALIBRATION，第一批不建立任务home。成功观测进入TRACKING；看不到标签、歧义或无图时输出诊断，旧pose不重打时间戳。新图像恢复后重新接受几何/时间一致的解；长中断清除上一位姿连续性约束，再定位不隐式改变地图或未来控制任务home。

姿态和位置继承图像采样时间；处理耗时与无图看门狗使用steady_clock。USB驱动时间戳含义要核验，未证实硬件曝光时间时报告为驱动时间，不称硬件同步。真机use_sim_time=false；离线rosbag回放可显式用仿真时间重现采样间隔，但绝不接执行输出。

单线程executor保证节点状态串行；AprilTag可有内部检测线程，但不允许它们直接改ROS节点状态。诊断定时器仅检查/发布健康信息，不生成新定位。目标处理频率先按约15～20Hz评估，选择设备支持的分辨率，再测Pi端到端延迟；20Hz是设计目标，不是已实测性能。

### 13.6 验收与后续接控制的边界

以下是后续精度评价的可选方法，11-03起不再作为ROS原型前置：在不同高度/位置做固定静止或已知位移，检查偏差、散布、方向/尺度、丢标和延迟。手动移动可查方向与量级，不能给出独立绝对精度；16张标签也不自动证明全缸覆盖。当前实际实验顺序以§13.13和README§13.14为准。

此前1cm绝对误差/5mm静止散布/2°航向/100ms延迟只是未确认的讨论预算，现不作为原型门槛。按目标行程、可用余量和实测延迟选择合理容差与低速；例如0.05m/s与100ms相乘为5mm运动量，只是预算示例。先核方向与尺度量级、真实更新和断图行为，再依据任务结果改善精度/速率。

遮挡标签、断开图像、重复/倒退时间戳、错误CameraInfo、未知ID时，确认没有持续伪新定位；恢复后检查绝对地图定位与跳变。平面位姿翻转或湿光路尺度偏差不能靠低通滤波隐藏；先改观测模型、工作区域或安装/照明。当前无DVL不阻止已知标签可见时的定位，但标签完全丢失后不能宣称长时间准确水平定位。

后续融合候选复用USTROV C++ Ekf。已有Estimator::OnVision只复制数值、没有坐标变换；PublishPose协方差仍TODO，IMU超时复位也未实现，不能直接rename话题就交给控制器。RealStateNode的详细接口和速度/协方差输出在V5确认，最终满足StateAdapter的map/FLU/时间契约。现有PointTrackingNode仍限制仿真时间，真机另按README§11.12固定航向短程路线接入；不在本视觉批次直接启动它。

10-07此处为完整视觉设计；10-21经用户确认只实施§13.10离线标定子集，构建/8项测试结果见README§13.8。在线相机、定位、地图、滤波等依Hippo复用缺口后续确认，未自动展开V0～V4；真实图像/米制验收仍需设备与录像。

### 13.7 AprilTag直接贴缸底：间距与成像条件（2026-10-19）

用户明确选择不加独立底板，标签直接固定到缸底。此前1200×350mm底板和140mm中心距只是未验证的施工示例，已被本方案替代；35cm板宽来自24cm两排标签包络加两侧各5.5cm施工余量，没有成像最优性依据。用户补充的“10cm离底能看见角点”已澄清为空气中图像可见，未运行检测、未验证水下，不等于已输出稳定ID、角点或位姿。原20～50cm为计划工作区间，若实际要在10cm运行，则将10cm纳入湿验证。

包装标注36h11、ID0～16、外尺寸100×100mm、码尺寸80×80mm；10-21用户明确实际现有16张，实际ID集合仍需识别记录，不再推定第17张或ID16必为备用。最终行列和间距按实测视野决定。相机内参与运行地图是不同数据，同一组标签可兼作两者的目标；不要求额外承载板，也不要求固定网格节距，X列间距与Y行间距可以不同。

**相机和算法要求分层：**

- 图像容纳图案：只证明在该高度/姿态能看到，不保证解码成功。应保留完整编码、黑框及周围可辨白边，避免裁切、遮挡、反光、失焦和运动模糊；最低高度侧重视野，最高高度/最大倾角侧重有效像素与清晰度。
- 检测：正确36h11字典，软件持续输出正确ID和同一标签有序四角；不能把零散可见的不同标签角点当作已完成解码。没有适用于所有镜头/曝光/分辨率的统一最小像素数或角度阈值，按正式图像模式实测检测率与最长丢检时间。
- 位姿：一个已知尺寸的完整标签、相机内参/畸变模型及其有序角点可以用于位姿求解，仍需处理平面解歧义和误差。不要求同屏16个或固定至少两个标签；多个有良好空间分布的完整标签用于冗余/改善约束，不是无条件精度保证。固定map定位还需实测标签位置/方向，机体位姿另需T_BC。
- 运动连续性：对计划经过的区域、实际高度与倾角检查标签交接；若全部标签丢失，该帧没有直接标签位置观测，IMU短时预测不等同持续绝对定位。定位误差用独立已知位移检验，不能只看ID成功率或重投影误差。

**间距的简化几何检查（本项目推导，非厂家指标）：** 用完整成品宽a=10cm作保守覆盖尺寸，外边净隙g，中心距d=a+g。相机正下视、图像轴与网格对齐、沿相邻标签中心连线移动时，在两标签中点要让相邻两张完整进入视野，需要该方向有效地面视野F≥2a+g；这也使一维相邻“至少一张完整”的可见区间衔接。有效F应剔除不清晰/校正裁切边缘，实际还须留余量；这不保证整个运动区始终同时有两张标签。二维网格分别检查F_x、F_y，并另验实际边界、偏航/俯仰/横滚。g=4/6/10cm时，对应几何下限F=24/26/30cm，不能用空气中120°商品视角代替湿光路实测。

物理容纳另算：沿135cm长边放8张10cm成品，排长=80+7g cm。不留端部余量时g≤55/7≈7.86cm；g=6cm排长122cm，居中端距各6.5cm，g=8cm排长136cm已放不下。两排横向间距可以另外增大，但可见性仍须单独验证；不把上述尺寸可容纳当作检测通过。

**直接安装与测量：**

1. 选一个固定缸底内角为施工参考P，X沿135cm长边、Y沿65cm短边、Z向上。在标签之外做可清除的测量基线；以实际ID记录，不以包装顺序代替ID。先用少量标签临时摆设，记录候选g_x/g_y。
2. 在最终图像分辨率、裁切/去畸变设置下，测实际工作高度的有效地面视野；先空气检查工具链，再用最终湿光路验证。把相机放在标签正上方、两标签中间和四标签之间，横纵移动并施加预期倾角，记录正确ID、完整角点、丢检和延迟。最低和最高运行高度都检查。
3. 根据标签与玻璃/缸底材料选可长期浸水的粘接方式，按产品要求干燥施工/固化；保持平整、不移位、无气泡翘边和完整白边，胶不覆盖图案，不撕破本体防水层。运输包装及遮挡纸签移除。相机浸水能力仍按最终装置单独确认。
4. 固定后复测每张边长、中心或四角、方向和标签表面高度，形成后续tank_tags.yaml输入。图案朝向统一仅方便施工，仍核对检测器角点顺序，不把全部标签旋转默认写成单位阵。没有独立底板时不再沿用旧板角坐标。
5. P用于测量，不自动等同任务home。若W的XY原点/轴与P对齐，W的z=0为建图参考水面，则标签平面z_W=-H，H量到实际标签表面；否则显式记录T_WP。标签移位后重新测量地图。

本节为布置/几何设计；10-21另已实现离线适配并用合成数据验证，尚未处理实际湿录像或完成米制定位。官方依据（阅读相关正文，非新增论文证据）：[AprilTag检测/位姿](https://github.com/AprilRobotics/apriltag#pose-estimation)、[OpenCV Board](https://docs.opencv.org/4.x/db/da9/tutorial_aruco_board_detection.html)、[OpenCV PnP](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html)。

### 13.8 官方C++示例的ID、角点与朝向检查（2026-10-19）

用户确认测试设备为有桌面的Ubuntu电脑，相机直连该电脑；不把WSL USB透传或Pi无桌面显示作为此步前提。复用官方example/opencv_demo.cc，运行命令和每项含义集中README§12。此步无需K/D或标签米制边长，仅检查检测，不创建本项目实现代码。

已阅读示例main函数：getopt_parse取得-c相机索引、-f字典、-x降采样参数→VideoCapture打开相机→tag36h11_create创建字典→apriltag_detector_add_family注册→循环cap>>frame取得图像→cvtColor转灰度→image_u8_t引用图像内存→apriltag_detector_detect返回各检测→det->id用于屏幕文字、det->p[4][2]为四角像素→line/putText画参考边和ID→imshow显示→每帧销毁detections。示例不读地图、不求相机/机体米制位姿，也不输出本工程ROS消息。仅人工预览，不自带项目验收用的逐帧统计/日志。

官方quick_decode_codeword会检查四个90°编码旋转并返回匹配ID/rotation；正常面内旋转不改变物理标签的ID。有序角点依据编码规范方向，不等于每帧图像几何上的左上角。示例绿边p0→p1、红边p0→p3，红绿交点为p0。固定相机观察同一张旋转时可验证ID不变，p0仍跟随同一物理角，不能以彩色边仍在画面某一侧作为要求。

地图要求实际ID、尺寸和角点/姿态相互一致。当前一ID只映射一个物理位置，ID相邻与空间相邻没有强制关系。可在图案/完整白边之外或背面标记解出的数字和参考方向。安装可旋转任意角度；若中心不动而图案转90°，T_WM旋转或有序世界角点也必须相应改变。最易测量的做法是把每张解码后的同一参考边对齐同一缸边，或直接量四个有序角点；不能凭不同图案的外观猜规范“上方”。

首步人工检查：每张单独识别并清点→面内旋转四方向检查同ID→少量标签交接/高度/倾角检查。用户随后提供多张标签带数字ID和彩色四边形的运行截图，证明该帧检测成功；图中具体拍摄高度、完整ID清点、连续性和湿光路未经验证。正式成功率/最长丢检、时间与湿光路定位精度仍需后续实现和实测。当前有官方工具的用户运行截图，没有自研定位运行或精度验收结果。

### 13.9 使用现有AprilTag湿标定与地图实测的数据契约（2026-10-21修正）

具体现场步骤/命令集中README§13。用户明确只有16张AprilTag，无棋盘格；本节撤回10-20独立棋盘格路线，以现有标签兼作标定目标。10-21已确认并实施§13.10离线适配，不填假参数；无需另打印/购买或给棋盘格做防水。完整地图/在线定位仍待后续。

复用FFmpeg V4L2保留原始MJPEG录像（仅设备支持模式时用-c:v copy），原生AprilTag检测提供真实ID和有序像素角点，再调用OpenCV C++标定接口；单标签采样/配对/保存已在§13.10实现。opencv_demo仅检测，旧opencv_interactive-calibration -t=chessboard命令不用于此流程；缺少defaultConfig.xml会回退默认参数，不是该错误目标类型的修复入口。

起步内参路线使用选定的同一真实ID：以实测黑框宽高构造标签局部Z=0四角，多位置/尺度/俯仰/横滚观测逐帧生成objectPoints/imagePoints。无需先测16张缸底位置、间距、水深或每帧相机姿态；每帧四点的冗余较少，视角/边缘覆盖与独立验证不足时不得仅凭低残差验收。联合多标签是后续可替换输入：需提供各ID在同一目标系中的实测角点，不能将不同标签各自原点的四角直接拼为一块目标；不同帧可见不同标签子集，不必全16张入画或重排标准AprilGrid。完整map测量单独服务运行定位，不作为单标签内参的前置门槛。

10-21已有用户录制日志：/dev/video3、MJPEG、1280×720、30fps、wet_01.mkv约2分13.5秒；用户确认最终湿光路且改变了俯仰/横滚/高度。用户报告单格10mm，并进一步确认检测外框宽高均80mm（0.080m），不将内部编码格当棋盘格角点。先复用录像筛选，不因旧工具没输出而要求重拍；尚未读取视频内容验证采样质量。

数据分别保存：原始视频与相机/标签目标/湿光路记录；模型/K/D/实际图像尺寸/采样与误差；手工实测ID/码边长/有序目标角点；相机刚性安装后独立测量的T_BC。目标长度统一m，K焦距/主点单位px，D依模型。拟CameraModel适配显式处理字段/模型；无数据不写占位参数。

地图沿用§13.3固定W，XY从固定缸底角P投影，Z零点为建图参考水面标记，标签表面z=-H；水位变化不隐式改地图。内参目标可直接选标签局部系、Z=0，无需预先求出它与W的关系；联合已测目标也用Z=0的平面坐标初始化，不能把未经转换的z=-H点直接当普通零平面初始化输入。角点按编码规范排序；贴正可由中心±半边长构造后排序，斜贴显式旋转或实测角点。几何来自独立尺量，不从尚未标定的视觉位姿生成“真值”反标自身。

验证分开：重投影误差核图像拟合，留出数据及独立50/100mm位移核方向/尺度/高度与边缘系统误差；相机刚性固定到机体后再用T_BC验证base_link位姿。当前opencv_demo没有这一步米制输出，拟定位节点仍未实现。平面水界面非严格针孔，首版湿标定是限定工作范围内的工程近似，不能承诺所有距离/边缘精度。

### 13.10 单标签录像离线标定工具：已确认设计与实现（2026-10-21）

**目标与复用。** 从已有wet_01.mkv选一个ID的多视角观测，使用已确认的80×80mm求相机内参候选并输出可追溯报告。复用AprilRobotics tag36h11检测、OpenCV视频/标定/FileStorage；自研C++17薄封装、选样和报告。沿用已有规划的rov_localization包；本批不创建定位/融合/相机ROS节点，不接USTROV、控制核心、PX4、推进器或Gazebo，不测完整map或T_BC。

**已有功能核对。** 本地USTROV b1208e5的top_lemniscate_demo_offboard.launch.py include外部visual_localization/top_localization.launch.py，但本地无该package.xml；fake_vision.cpp从ground_truth/odometry复制pose并延迟发布，不处理真实图像。Hippo官方Camera Calibration文档明确calibration.launch.py使用标准ROS棋盘格标定器，无法直接处理当前tag36h11录像。当前增量是原生检测输出到OpenCV标定输入的离线适配，最终复用清单优先于上一条完整新包目录；不需要先完成在线定位/融合工程才算K/D。录像先检测/选样，不承诺无需补拍。

**构建选择。** 沿用rov_control_core/CMakeLists.txt已有模式，ROV_LOCALIZATION_WITH_AMENT默认ON供colcon，设OFF可用普通CMake在桌面Ubuntu构建，不要求该电脑安装ROS。当前库仅OpenCV/AprilTag依赖。AprilTagDetector只封装本次离线调用；后续在线定位优先复用Hippo现成图像/检测组件，此类是否复用按真实缺口决定，不强制另写完整在线检测链。

| 已新增文件（相对ROV_Control/src/rov_localization） | 职责、输入输出/状态 |
|---|---|
| CMakeLists.txt、package.xml | 构建纯C++库/calibrate_camera、可选ament导出、正式CTest入口；记录实际依赖版本 |
| include/rov_localization/vision_types.h | TagDetection、CalibrationOptions、CalibrationView、CalibrationResult纯数据；无ROS类型/线程 |
| include/rov_localization/apriltag_detector.h、src/apriltag_detector.cpp | AprilTagDetector拥有官方family/detector，灰度图→真实ID/有序像素角点/解码信息；不求位姿、不需K/D |
| include/rov_localization/camera_calibrator.h、src/camera_calibrator.cpp | CameraCalibrator持有本次配置、候选观测、选定帧、结果/诊断；负责下表流程 |
| src/calibrate_camera_main.cpp | 解析视频/配置/新结果目录，构造校准器并run，打印路径与退出码；无优化公式 |
| config/calibration_options.yaml | tag36h11、width_m=height_m=0.080、自动/指定ID、选样/质量/覆盖与模型/求解选项；不写假K/D。FileStorage输入说明其YAML头要求 |
| test/test_camera_calibration.cpp | 正式C++几何/角点旋转/合成投影恢复/退化与错误输入/不覆盖输出测试；不把合成测试叫水中精度验证 |

**数据契约。** TagDetection含id、corners_px[4]、hamming、decision_margin。直接复制原生det->p[0..3]，不按图像左上角重排；decision_margin是解码信息，不当角点协方差。CalibrationView含frame_index、video_time_s/来源、id、原图尺寸、四角px、中心/面积/四边形形状与清晰度；时间仅用于去密集重复，不当曝光时间/控制dt。候选数量有界，不缓存整段视频。Options持有路径、80mm宽高、目标ID与所有筛选/求解配置，入口统一检查。Result含model、image_size、K/D、逐帧目标→相机外参、RMS/逐帧误差/覆盖诊断、ID/帧号、依赖版本和候选状态。

K为3×3，fx/fy/cx/cy单位px；首版明确采用pinhole模型，D顺序k1,k2,p1,p2,k3，不因120°宣传强行称鱼眼。角点/每帧tvec单位m、rvec单位rad。标签局部系L以码中心为原点，按官方H与p[0..3]映射到(-w/2,+h/2,0)、(+w/2,+h/2,0)、(+w/2,-h/2,0)、(-w/2,-h/2,0)，w=h=0.080m。该轴随编码规范定义，绝不随图像上下改变。L与逐帧外参不是home、map或T_BC，内参不需先量L→map。

| 类/函数 | 输入 → 输出 | 状态、调用关系与失败边界 |
|---|---|---|
| main / loadOptions | CLI路径、YAML → Options或具体错误 | 核文件可读、宽高/选值合法、结果目录不存在；原视频只读、拒绝覆盖旧结果 |
| AprilTagDetector::configure / detect | 配置 / 原尺寸8位灰度图 → detections | 创建/析构官方资源，复制检测结果再释放；不预先用未知K去畸变，不自写解码或无解释二次角点修正 |
| CameraCalibrator::run | Options → Result/失败报告与退出码 | 清空本次计数/候选，按扫描→选ID→选帧→求解→检查→保存顺序调用 |
| scanVideo | 视频路径、检测器 → 按ID候选、逐帧/拒绝统计 | VideoCapture顺序读取；实际尺寸固定，变化即报错；记录帧号/时间来源。CAP_PROP_FRAME_COUNT可能估算，差异仅记录告警，不能据此判损坏。read=false的EOF/解码错误区分限制显式报告；坏检测跳过并记原因 |
| selectTargetId | 候选组、自动/指定ID → 一个ID或不足原因 | 自动按有效二维覆盖/尺度变化、数量与ID作确定性排序；指定ID不替换。同帧重复ID不拼接；不能因样本不足偷偷把未知几何多标签合并 |
| selectViews | 选定ID观测与配置 → 拟合/留出帧、覆盖报告 | 核清晰/完整/几何、中心/尺度/形状差异与密集重复；二维形状只作多样性代理，无K时不声称已测真实倾角。约20～30个不同清晰视角为起步目标，非数学下限/精度承诺；按片段/视角分组留出，不随机拆相邻帧充当独立验收 |
| makeObjectPoints / solveIntrinsics | 宽高、对应像素 → L四角、K/D、逐帧外参 | 同一L四角用于各帧，cv::calibrateCamera联合求内参与每帧外参；明确pinhole及flags。首版不自动切模型或把fisheye D混入 |
| evaluateResult | 结果、拟合/留出组 → 数值/覆盖/退化诊断、逐帧px误差 | 核参数有限、正焦距、样本与求解状态；projectPoints核残差。留出组仅求外参，不回调K/D；报告单一正视/尺度、边缘覆盖不足、系统残差等。低重投影误差不等于厘米精度 |
| saveResult | 数值有效候选、诊断、新目录 → XML/报告/CSV | camera_wet.xml写模型/K/D/尺寸/来源/候选状态，非直接CameraInfo文件；calibration_report.yaml记录统计/拒绝/质量；selected_views.csv记录ID/帧/误差。不足/失败只写原因，不造参数；写盘失败报错，不覆盖旧数据 |

**运行与状态所有权。** 单个离线进程、一个顺序控制流程。每次读到视频帧触发检测，扫描结束后选样并求解；无ROS回调/定时器/topic/service。原生检测器内部工作线程可配置，但detect同步等待、结果复制后进入下一帧。CameraCalibrator独占候选/结果，无跨回调共享状态；构造/run开始初始化本次状态，每次新运行重新开始，无热加载。耗时用steady_clock，视频时间不当控制时钟。

**输出/维护。** 新结果目录建议~/vision_data/calibration_wet_01/results_01/，已有wet_01.mkv保持只读。配置与正式源码/测试入Git，原始视频/参数试验结果/CSV在工作区外数据目录，构建/log按既有规则忽略。只更新README和本设计，不新增重复阶段.md。真实测得K/D以后显式转换到ROS CameraInfo/运行配置；不通过改后缀或frame字符串冒充适配。

**验证顺序与边界。** 已用已知K/D和多倾角合成投影核角点/拟合/退化拒绝，再用真实36h11图案旋转核ID/p序，正式测试保留。lab随后实际处理了原视频并提供候选XML/报告/CSV，结果见README§13.10；本机未读取原视频，不把候选XML当水中定位验收通过。独立尺量和高度/边缘检查可用于精度评价；11-03不再将其作为ROS原型前置，当前顺序见§13.13。

用户随后明确“继续执行”，本节范围已授权并实现。真实使用与软件验证结果集中README§13.8；在线视觉各节点仍是候选设计，未自动扩展实施。新增源代码经过clang-format，详细中文注释；没有修改USTROV或控制链。

实现细化：CameraCalibrator::describeView从图像提取完整性/最小边/清晰度/二维特征；scanVideo使用固定种子有界蓄水池，按帧号/文件FPS抽样并记录后端/EOF限制。selectViews使用特征空间最远点贪心，再按时间组留出，未将随机相邻帧拆分冒充独立验收。所有试验选值在YAML，读取时逐项要求字段存在并校验；min_fit_views至少10，支撑两组各至少5视角的焦距检查，默认20/5不是理论保证。

兼容修订：Ubuntu24.04的AprilTag3.3.0包CMake导出含错误路径，优先pkg-config、缺.pc时回退原生CONFIG，头目录显式查找；测试按需链接Debian单独的apriltag-utils。OpenCV4.6 calibration.cpp计算标准差使用total_points-nparams，在每帧四点时为负并返回NaN，而已知投影K/D恢复正确；本工具不依赖该标准差。evaluateResult新增内部checkFocalStability：拟合视角交替拆两组，各调用cv::calibrateCamera，与全组fx/fy比较，取最大相对变化对照YAML的max_relative_focal_change；这是子集一致性，不是统计不确定度。其余法线、留出残差、径向折返检查保留。没有新增优化器或修改系统库。

0.1.1（r2）实际报告驱动修复：首轮lab报告4002帧/容器4006帧，旧scanVideo提前误判，CSV仅表头，尚未选帧/求解。依据OpenCV4.6 FFmpeg get_total_frames源码，将元数据差异改为诊断：ScanStatistics保存signed frame_count_difference与frame_count_warning，saveResult记录tool_version，eof_limit覆盖有元数据时也不能区分结束原因。修复本身没有改选样/求解/质量选值；新增临时AVI15帧/元数据19帧回归，共9项测试通过。lab已重跑并生成候选参数；用户随后单独将本次实验留出门槛从2.0改为2.3px，完整结果见README§13.10。其状态为candidate_requires_metric_validation，尚无地图/T_BC或独立米制验收。

### 13.11 单标签只读位姿实验：确认范围与函数设计（2026-11-02）

用户在前一轮最小工具说明后明确“直接开始改”，本批实施录像/桌面USB采集→已有检测→固定内参PnP→相机在标签系位姿→显示/CSV。复用AprilTagDetector、OpenCV采集/IPPE/LM/投影；不另写检测器/优化器。只做实验必要通路，不新增地图、融合器、ROS图像节点、控制发布器或通用插件框架；USTROV和执行器链保持原样。后续ROS集成可复用本批数学类，但属于另批。

| 文件/函数 | 输入→输出 | 内部状态与调用/边界 |
|---|---|---|
| tag_pose_estimator.h：CameraModel、TagPoseOptions、TagPoseEstimate | K/D/尺寸/候选状态；实验选值；has_pose/valid/ambiguous/reason、T_CL、p_LC/R_LC/RPY/误差 | 单位在字段后缀；无ROS类型。has_pose只代表有候选，不能代替valid |
| tag_pose_estimator.cpp：loadCameraModel(path) | 原camera_wet.xml→CameraModel | 只读；核pinhole/plumb_bob五参数、尺寸/K/D数值，不重新标定 |
| loadTagPoseOptions(path) / validateOptions | tag_pose_options.yaml→选值 | 入口核尺寸/ID/解码/误差/帧率；不逐帧重复检查固定参数 |
| TagPoseEstimator构造 / camera / options | 模型与选值→只读求解器/访问器 | 深复制K/D，持有固定模型与选值，无历史位姿或滤波状态 |
| objectPoints() | 80mm宽高→L四角 | p0(-w/2,+h/2)、p1(+,+)、p2(+,-)、p3(-,-)，Z=0；沿用标定规范 |
| estimate(detections) | 本帧原生ID/四角→TagPoseEstimate | 只接指定ID，拒绝同帧重复ID/坏角/小边/解码超限；局部变量保存两解和细化结果，丢检不补上一帧 |
| evaluateCandidate / rotationDifferenceDeg | 某候选外参/实测角点/K/D→正深度与RMS/两解旋转角差 | solvePnPGeneric(IPPE)两个平面解分别RefineLM；只采纳正深度且原图误差不增加的细化结果；K/D固定 |
| estimate内坐标变换 | 最佳T_CL→p_LC=-R_CL^T*t_CL、R_LC=R_CL^T | L标签局部、C光学右下前；abs(p_LC.z)为到平面距离。RPY仅显示，完整旋转保留 |
| tag_pose_preview_main.cpp：main / runPreview | CLI输入/新目录→进程退出码和实验结果 | 一个顺序循环独占VideoCapture、AprilTagDetector、求解器、CSV/计数；USB或视频二选一，首帧/每帧尺寸核对 |
| writePoseRow | 时间/检测/本帧结果→每帧CSV | 所有读入帧记录valid/reason，失败无候选时写nan；保留候选、角点与R_LC供复查，不把失败候选当测量 |
| showPose | 原图/结果/K/D→角点编号/XYZ轴/数值窗口 | X红/Y绿/Z蓝；未校正图配原D，不二次去畸变。ASCII叠字、中文终端 |
| onInterrupt / runPreview退出 | q/Esc或SIGINT→结束循环/释放并保存 | signal只置sig_atomic_t标志，主线程落盘。run_info记录来源/实际ID/选值/帧数/停止原因；输出新目录拒绝覆盖 |
| config/tag_pose_options.yaml | 实测边长/ID/可调实验筛选→启动配置 | 默认ID16/80mm；改后重启，不热加载。实际命令行覆盖ID另记run_info |
| test/test_tag_pose.cpp、CMakeLists/package.xml | 正式几何/图案/CLI测试、构建/安装→软件证据 | 新增9项定位测试及原9项标定回归；版本0.2.0，GUI只链接预览入口，几何库不依赖highgui |

**采样/状态。** read成功的一帧触发一次detect和estimate，顺序计算、写行、显示；无ROS定时器/回调/额外控制线程。detect内部线程同步等待返回。视频time_s由帧号/文件FPS，相机为read返回后steady_clock相对首帧；都不是曝光时间或控制时钟。本批不计算速度/控制dt。processing_ms不含采集等待、GUI和落盘。进程每次构造初始化状态，不存在位置归零服务或跨ID自动home。

**假设/验证。** 标签固定且80mm几何可信，原图模式/光路与XML一致；L不是ENU/NED、map或机体。平面两解误差差<=0.15px且旋转差>=5°则valid=false/ambiguous_pose，选值只是启发式而非可观测性保证，不借历史滤波隐藏翻转。11-03用户明确以原型效率为先：独立50/100mm和固定静止记录改为可选精度检查，直接推进§13.13的ROS位姿接入；闭环前仍须确认方向、尺度量级和数据新鲜度。前一轮K/D与本轮合成测试不能替代真实水下精度。操作和已运行范围集中README§13.11，不新增重复阶段文档。

### 13.12 机载相机部署接法更正（2026-11-02）

用户已明确相机固定ROV、USB接Pi、Linux笔记本有线连接Pi。运行位置改为Pi本机：VideoCapture读Pi的/dev/videoX，原detect/estimate/CSV函数链保持原样，笔记本SSH仅操作/显示终端并scp取数据。aarch64须由Pi原生编译源码，不复制x86 build；设备路径现场确认。默认display=false不要求Pi有桌面；可选ssh -X以现有showPose显示窗口，X11条件和性能需现场确认。本轮未新增或改动C++/ROS接口，只补README§13.12分终端操作。

相机刚性安装只改变实验操作：可手动平移整台ROV检查位姿变化，不要求提前测T_BC；旋转会引入杆臂位移，机体中心位姿仍需安装外参。数据原点仍是固定标签L，未因相机上机变成home或map。随后用户Pi水中采集/求解已得到真实记录（README§13.13），X11、端到端时延及米制精度仍未验证；后续部署方案见下节。

### 13.13 面向实际水缸的最小原型计划与函数设计（2026-11-03，本批已实施）

**任务和范围。** 用户要求基础可运行、误差满足实验需要，不以计量级精度工程为目标。现有湿标定XML、80mm标签和97帧连续有效记录足以继续ROS接入；固定静止统计、100mm专门试验、全16张地图、复杂滤波和完整测力均不作本批前置。最终首个运动任务是沿135cm长边、小范围、近固定航向到点，深度先监测。水缸宽65cm，按当前Hippo式控制接口不预设独立横移推力；实际安装轴向仍待核对，暂不安排大转弯、任意XY轨迹或三维保持。5～10cm前向目标是拟用起步量级，实际取值须落在完整标签视野和机体可用余量内。

**批次与复用。**

1. 本批：实时单标签相机位姿→ROS→笔记本RViz，推进器不动作。复用AprilTagDetector、TagPoseEstimator、loadCameraModel/loadTagPoseOptions，继续用ID16及原K/D，不重写检测或PnP。
2. 后批：配置粗测相机安装T_BC，把相机位姿变成机体位姿；定义Z向上的局部世界W、固定标签T_WL，建立第一次有效机体定位的home。复核USTROV IMU/压力和C++ EKF接口，再选择最低限度的速度/角速度来源；不能把缺少的速度填零接控制器。
3. 后批：只读运行真机控制计算，再验证低幅方向与停机，最后5～10cm纵向到点。既有PointTrackingNode参数入口强制use_sim_time=true，且自带Hippo物理分配；保留该仿真入口，真机另做薄适配，复用已核实的USTROV执行桥。一次只能有一个命令源。
4. 需要跨标签运动时才测相邻2～4张ID的位置/朝向，加入局部地图；不为了第一步测齐16张，也不切ID就重置原点。

**实际部署选择。** Hippo当前官方文档使用Pi发布压缩图像、板外PC检测定位。考虑实测Pi现有工具约2.3Hz，本批按同一部署方式设计：Pi复用现成C++ usb_cam采集，lab运行自研薄ROS包装与RViz。11-03用户日志确认Pi的usb_cam 0.8.1拒绝旧配置mjpeg并退出；上游raw_mjpeg直通也有已报告的分支不匹配，当前改用mjpeg2rgb解码为RGB，再由compressed_image_transport编码JPEG发送。分辨率、源header及lab接口保持，Pi多一次解码和编码，性能待实测；不再将当前路径称为原始MJPEG直通。现有本地USTROV工作区仍无visual_localization源码包，不能直接声称整套Hippo视觉EKF已经运行。这里复用Hippo部署思路及现有AprilTag/OpenCV求解；暂不引入上游Python视觉EKF或另一个重复检测节点。

~~~text
Pi: USB相机MJPEG → usb_cam解码RGB → 压缩插件编码JPEG（1280×720，保持湿标定光路）
                   ↓ /uuv00/vertical_camera/image_raw/compressed
                   ↓ 以太网DDS，保留源图像header.stamp
lab: TagPoseNode::onImage → JPEG解码 → 灰度 → detector.detect
                                          → estimator.estimate
     camera_wet.xml + tag_pose_options.yaml ──────┘
             ├ valid → /uuv00/vision/camera_pose（PoseStamped）+ TF
             ├ 每帧状态/处理耗时 → /uuv00/vision/diagnostics
             └ 原图叠角点 → /uuv00/vision/debug_image（仅lab本地显示）
     RViz/rqt查看；rosbag按需记录图像、位姿和诊断
~~~

**文件、类和函数。用户已确认并实施为0.3.0，下表为本批实现；后续机体变换/融合/控制仍另批。**

| 新增或修改文件（相对src） | 函数/入口 | 输入、输出与内部状态 |
|---|---|---|
| rov_localization/include/rov_localization/tag_pose_node.h；src/tag_pose_node.cpp | TagPoseNode构造、loadConfig() | 读取XML路径、现有TagPoseOptions路径、frame_prefix、超时及调试开关；由prefix与目标ID派生frame名；初始化只读求解器、唯一检测器、订阅器、发布器和250ms健康定时器。参数启动只读，构造失败报告具体配置，不假造内参 |
| 同上 | onImage(CompressedImage) | 检查源frame、递增时间和JPEG/尺寸，解码为原始BGR/灰度，调用detect→estimate；单帧局部数据不跨帧复用。更新最后输入时间/计数/当前原因，通过检查才调用publishPose；每次处理后publishDiagnostics，按开关publishDebugImage |
| 同上 | publishPose(estimate, source_header) | p_LC与R_LC→米、单位四元数PoseStamped；header.frame_id=uuv00/tag_16，时间沿用输入。TF为tag_16→vision_camera_optical，使用独立显示子帧避免与USTROV base_link→camera的静态TF发生双父冲突 |
| 同上 | publishDebugImage(image, detections, estimate, header) | 原图叠ID/角点序号和有效状态，用sensor_msgs/Image供lab本地查看；不去畸变后再用原D计算。不重写检测/求解，图像状态与本帧一致 |
| 同上 | publishDiagnostics()、onHealthTimer() | 发布ID、valid/reason、收到/处理数量、解码/检测/PnP耗时及最近输入距今时间。steady_clock检查断图；定时器只更新状态，不重新发布旧位姿或TF |
| rov_localization/src/tag_pose_node_main.cpp | main(argc,argv) | rclcpp::init→构造节点→单线程spin→shutdown；不封装算法，无控制输出 |
| rov_localization/CMakeLists.txt、package.xml | ROS构建/安装 | 保留WITH_AMENT=OFF的两个离线CLI；ament模式增加上述节点及rclcpp、sensor_msgs、geometry_msgs、diagnostic_msgs、tf2_ros等必要依赖；OpenCV解码用imgcodecs；数学库仍不依赖ROS |
| rov_bringup/config/usb_camera.yaml | usb_cam参数 | Pi设备/dev/video0、1280×720、MJPEG、受设备支持的帧率、optical frame；配置不证明实际帧率。原分辨率保持，避免随意缩图后误用K |
| rov_bringup/config/tag_pose_ros.yaml | ROS包装参数 | 原XML/选值文件的路径、frame、话题、断图提示和调试开关；不复制一套K/D或质量门槛。driver若无已标定CameraInfo，本节点不使用其零内参，明确以XML为模型源 |
| rov_bringup/launch/usb_camera.launch | XML启动 | 仅在Pi启动usb_cam，图像话题按vehicle_name组织；不启动core/解锁/控制 |
| rov_bringup/launch/tag_pose_view.launch；rviz/tag_pose.rviz | XML启动与RViz | lab启动TagPoseNode和可选RViz，固定帧tag_16、显示相机Pose/TF/调试图；不把tag_16叫map/home |
| rov_bringup/package.xml | 运行依赖 | 声明新增定位与相机启动依赖；已有CMake安装launch/config/rviz目录可复用 |
| rov_localization/test/test_tag_pose_ros.cpp | 正式ROS接口测试 | 合成JPEG+已知K/D输入→位姿坐标/四元数/源时间；无标签/重复时间/尺寸错误/断图不产新位姿，恢复后可继续。不把这些软件测试写成实机精度证据 |

**时间、状态和并发。** 相机驱动是独立进程。定位单线程executor；onImage与onHealthTimer串行访问成员，原生AprilTag内部线程同步返回，不直接修改ROS状态。订阅采用sensor-data、keep_last(1)处理积压时的最新样本；这限制本地队列但不保证驱动/网络无积压。只保留最后输入源时间、接收steady时间、最后有效接收时间、计数和诊断原因，不维护预测轨迹。启动清空这些状态；换ID/光路参数重启；本批无reset服务、home或控制周期。首帧开始正常观测；坏帧停止新位姿输出并说明原因；断图定时报告。RViz可能保留最后显示，应同时看诊断/时间戳。

驱动时间不预先称曝光时间。pose保留源图像stamp，处理耗时用本机steady_clock；Pi/lab未确认时钟一致前不把now-stamp当端到端延迟。后批接反馈前核对两机时间、输入新鲜度与实际更新间隔；可将同一节点迁回Pi，无需重写数学层。本批不发布Odometry，不填零速度/零协方差冒充完整状态；ROS标量姿态以四元数为主，角度文本仅显示。

**下一批外参的明确边界。** T_AB定义为把B系点变到A系。现有求解输出T_LC；相机安装T_BC实测/粗测后，机体位姿T_LB=T_LC·inverse(T_BC)，在约定世界系中为T_WB=T_WL·T_LB。标签局部L并不保证Z向上；进入Hippo估计器前必须通过T_WL对齐坐标和高度基准，不能直接重命名为map。home取第一次有效机体位姿位置与初始水平航向，和硬件通电时间区分。先用尺量安装平移和确认安装朝向即可，不要求复杂手眼标定。

11-03用户提供安装粗量并确认FLU（此前FRU为笔误）：定位机体B暂以飞控板中心为原点，+X以Pixhawk前向箭头为准；镜头位于后方5cm/下方12.5cm，竖直向下，图像上方对应机体右侧。在FLU中t_BC=(-0.050,0,-0.125)m；光学X图像右/Y图像下/Z镜头前给出X_C=-X_B、Y_C=+Y_B、Z_C=-Z_B，因此R_BC=diag(-1,1,-1)，ROS顺序四元数(x,y,z,w)可取(0,1,0,0)。此安装模型由用户粗量与朝向描述确定，不是独立外参标定。飞控板中心并不自动等于质心或内部IMU测量点。后续位置换算p_LB=p_LC-R_LB·t_BC，R_LB=R_LC·R_BCᵀ；必须先把安装偏移旋转到L，不能把B中的三维偏移直接加到标签系位置。机体/home函数设计见§13.14，尚未创建实现。

**本批实际实验。** 仍用ID16完整可见的约25cm附近位置：手动小幅前/后、左/右、转动，lab看图像与位姿方向；粗量一个位移只查尺度量级，不要求单独精密台架或反复CSV。遮挡一次应停止新pose，恢复可继续；记录实际更新率与明显延迟。先提出3～5cm级的小范围任务误差作为后续原型讨论预算，而非实测精度或固定验收标准；若目标行程同样只有5cm，必须有更小的不确定性或改成更有分辨意义的行程。几何错误、旧数据冒充新数据和电机方向错误不能靠放宽精度预算掩盖。

用户确认后完成0.3.0实现：三个C++源/头文件及正式ROS测试、两个XML launch/两份配置/RViz、构建依赖。数学求解和旧CLI保持原实现。消息使用标准类型；调试BGR图直接填Image，不额外引入cv_bridge；frame_prefix启动只读。5项ROS接口测试与18项旧测试共23项通过，两个launch参数解析及只读定位节点实际启动/退出通过；临时数据清理，正式C++测试保留。尚未接用户USB/Pi或验证跨机/RViz真实窗口，操作与证据见README§13.15。最终Pi独立计算仍是用户目标，运行位置可切换，不把当前约2.3Hz当硬件上限。

### 13.14 机体观测、Hippo EKF 与融合 home（2026-11-03）

用户已确认实施。原纯视觉 home 设计由本节替代：唯一正式 home 建立在融合状态之后。自研新增独立 `rov_state_estimation` 包，几何、算法适配和 ROS 接口分层；已有 `rov_localization` 的检测/PnP 保持职责，不复制或改写上游 EKF。`tag_pose_view.launch` 仍能单独预览相机，新 `hippo_fusion.launch` 组合视觉与融合。当前只读定位，不接电机或仿真 PointTrackingNode。

**坐标与数据契约。** `T_AB` 把 B 系坐标变到 A 系；平移米，角度弧度，四元数 ROS/YAML 为 xyzw，Eigen 构造为 wxyz。

- B：飞控板中心，FLU，X 前/Y 左/Z 上，前方以 Pixhawk 箭头为准。
- C：相机光学 X 右/Y 下/Z 前。已知相机后5cm、下12.5cm、镜头向下、图像上方朝机体右；`t_BC=(-.050,0,-.125)m`，`R_BC=diag(-1,1,-1)`。
- L：ID16 原生标签系；W：该标签中心的局部 Z 向上坐标，`R_WL=diag(1,-1,-1)`，`t_WL=0`。平贴水平缸底为当前假设，W 不赋予东/北地理方向。
- H：融合初始化通过后的首个机体位置和水平航向；Z 保持向上，启动 roll/pitch 仍保留。它是软件完成初始化的原点，不是从电源上电瞬间追溯的位置。

~~~text
R_LB = R_LC * R_BC.transpose()
p_LB = p_LC - R_LB * t_BC
R_WB = R_WL * R_LB
p_WB = R_WL * p_LB + t_WL
p_HB = R_WH.transpose() * (p_WB - p_WH)
R_HB = R_WH.transpose() * R_WB
~~~

压力初始化寻找源时间差不超过 `pair_tolerance_s` 的视觉机体高度 z0 与压力 P0，后续 `z = z0 - (P-P0)/(rho*g)`：P 为 Pa，rho 为水密度 kg/m³，g=9.81m/s²，z 为标签平面上方高度 m。因此允许直接在水中启动，无须把首次压力误认为水面。当前把压力感测点相对飞控中心的高度变化近似为一致；不包含压力安装杆臂补偿或传感器比例标定，大角度姿态时应另核该误差。

**输入输出。** 以下位于 `/uuv00` 命名空间，车辆名前缀可配置。

| 话题 | 类型、坐标与单位 | 用途 |
|---|---|---|
| `vision/camera_pose` | PoseStamped，L 中的光心位姿 | 原 TagPoseNode 发布，源时间来自 Pi 图像 |
| `imu` | Imu，FLU，比力 m/s²、角速度 rad/s | USTROV 桥已完成 FRD→FLU，忽略其无效 orientation |
| `pressure` | FluidPressure，Pa | 原桥压力观测，来源/比例需现场确认 |
| `vision/body_pose` | PoseStamped，W 中的飞控板中心 | 纯视觉观测，供比较 |
| `state/pose` | PoseStamped，W 中的融合机体 | 初始化通过后发布；观测过期时可继续惯性预测，诊断降级 |
| `state/pose_home` | PoseStamped，H 中的融合机体 | home 初始化后发布 |
| `state/velocity_body` | TwistStamped，B 中的线速度 m/s 与角速度 rad/s | 线速度从 EKF 世界速度旋转；角速度为 IMU 减 EKF 陀螺偏置 |
| `state/diagnostics` | DiagnosticArray | 状态、输入时间、压力对齐、home、拒收原因、倾斜方差 |
| `state/reset_home` | Trigger 服务 | 清 home，等待请求后的新视觉与就绪融合输出重建，不重置 EKF/压力基准 |

没有发布 Odometry：原库不导出完整 P 矩阵，不能以全零协方差冒充精度，也没有为了调用仿真控制器伪造其状态契约。将来控制接入可直接消费已有 pose/twist 并增加对应新鲜度和权限检查，另批设计。

TF：`vision_world → tag_16 → vision_camera_optical` 为视觉显示支路；`vision_world → home → fused_body` 为融合支路。tag 变换静态发布；home 值在重设前固定，但随融合状态源时间动态发布，支持显式重设。使用 fused_body 避免与 USTROV 已有 base_link 的父子关系冲突。

**文件和函数。** 路径相对 `ROV_Control/src/rov_state_estimation`。

| 文件/类 | 关键函数 | 输入、输出、内部状态与调用关系 |
|---|---|---|
| `include/.../frame_adapter.h`、`src/frame_adapter.cpp` / FrameAdapter | `cameraToBody` | 上列外参链，输入 T_LC、输出 T_WB；无检测/滤波 |
| 同上 | `isValid`、构造函数 | 检查有限值、单位四元数和固定安装变换 |
| 同上 | `initializeHome`、`toHome`、`resetHome`、`home`、`config` | 仅保存固定配置和可选 T_WH；航向水平投影小于0.1时等待，不用初始倾斜定义水平系 |
| `include/.../hippo_fusion.h`、`src/hippo_fusion.cpp` / HippoFusion | 构造函数 | 校验参数，持有上游 Ekf、观测缓存、时间/积分累积量、初始化和故障状态 |
| 同上 | `setVision`、`setPressure` | 检查有限值、单调源时间与相对 IMU 时间窗口，缓存新观测；不积分、不重发旧观测 |
| 同上 | `tryAlignPressure` | 选相近时间的一对视觉高度/压力，保存 z0/P0，仅建立一次 |
| 同上 | `pushImu` | 首帧只设时间基准；后续按实际dt分段积分，补齐严格10ms后调用updateFilter；例如250Hz的4+4+4ms被分为10ms窗口与2ms余量 |
| 同上 | `updateFilter` | 每个10ms窗口：SetImuData→feedObservations→Ekf::Update→读取输出→updateReadiness；返回最新融合结果 |
| 同上 | `feedObservations` | 逐条送入未处理压力及最新未处理视觉；压力换高度，视觉同半球四元数与时间兼容补偿，调用 SetBaroData/SetVisionData |
| 同上 | `updateReadiness` | 观测新鲜、上游 AttitudeValid、等待启动时间、融合接近视觉持续0.5s后置 initialized；之后丢观测只降级，不重建home；观测恢复且融合/视觉重新接近才恢复READY |
| 同上 | `reject`、状态/getter 函数 | 统计拒收原因；IMU时间缺口超限或非有限滤波结果锁定故障，需要重启节点 |
| `include/.../fusion_node.h`、`src/fusion_node.cpp` / FusionNode | `loadConfig`、构造函数 | 只读参数、三订阅、四状态输出、诊断、两种TF、服务、250ms健康定时器 |
| 同上 | `onCameraPose` | 核frame→cameraToBody→setVision→发布视觉机体观测，保留相机源stamp |
| 同上 | `onPressure`、`onImu` | 核frame，分别缓存压力/推动EKF；只有新IMU推动状态发送，忽略Imu.orientation占位 |
| 同上 | `publishState` | 发布源时间状态；把世界线速度旋到B；就绪时初始化home；发布home位姿与TF |
| 同上 | `publishStaticTag`、`publishDiagnostics`、`onResetHome` | 静态地图关系、健康检查、显式home重设；定时器不补发旧pose |
| `src/fusion_node_main.cpp` | `main` | init→构造→单线程spin→shutdown；启动参数错误报告退出 |
| `test/test_hippo_fusion.cpp` | 正式几何/EKF测试 | 独立解析真值、真实上游库、延迟5Hz视觉、200/250Hz IMU、压力、运动/遮挡/时序 |
| `test/test_fusion_ros.cpp` | 正式ROS测试 | 合成数据经DDS进入实际节点，检查home服务、frame/stamp、停止IMU后不补状态 |

Bringup 新增 `config/hippo_fusion.yaml`、`launch/hippo_fusion.launch`、`launch/sensors_readonly.launch`、`rviz/hippo_fusion.rviz`；package.xml 增加新包运行依赖。前一个入口复用原视觉节点；后一个直接启动现有只读传感器桥，可选 Agent，与已有 core 二选一。

**时间、线程和适配边界。** 三类 header 均须处于 Pi 的 ROS 系统时间基准。已有桥用首次 PX4 boot time 与 Pi now 的差建立固定偏移；相机同在 Pi。lab 的接收时刻仅用于通信健康检查，不参与积分。Pi 桥重启/时钟跳变后应重启融合。原库按10ms周期构建状态与协方差，本层按源时间把IMU间隔切分并积累到严格10ms，区间采用当前采样值矩形积分；200Hz/250Hz输入均已测试，实际低频/大抖动输入仍需核验，不宣称配置100Hz就是实测100Hz。

原 `SetVisionData` 会减 `vision_delay_us + 5ms`，且 buffer 长度又依赖该参数。本层保留 `history_s` 长度，并在库入口补回相同量，使库中观测时间仍是相机源时间，不重复补偿延迟；超出历史窗口的视觉明确拒收。库内部视觉超时仍沿用其实现，本层独立以原始源时间给出READY/DEGRADED，避免把预测当新视觉。

所有回调/服务/诊断由单线程 executor 串行执行，只有它修改节点和融合缓存；上游 EKF 同步调用，没有另建控制线程。AprilTag 原有内部线程属于另一视觉进程，本包不参与。第一次有效输出初始化home；reset_home仅清其存储并记录当时视觉stamp，必须等更新观测后重建；遮挡恢复保留home。IMU缺口超过0.10s锁故障，不虚构缺失积分。

### 13.15 复用的上游实现与保留边界

本轮使用本地 USTROV f22f647 的 `ustrov_state_estimation` 计算库；未修改子模块源码或指针。`Estimator` 原ROS包装未启动，因其压力首30帧按水面归零、输出硬编码map/协方差未实现/速度无frame，与当前实验契约不一致。

`Ekf::PredictState` 使用角速度积分姿态、比力积分速度并扣重力；`UpdateHeightFusion` 默认压力高度；`UpdateVisionFusion` 用视觉XY与完整四元数校正。`FuseOrientation` 仍使用固定0.01四元数分量噪声，本层 `vision_position_std_m` 只调位置噪声，不冒称能调其姿态权重；本层在输入处处理 q/-q 同姿态符号。它是当前库的16维四元数分量EKF，不称为新写的15维ESKF或VINS。

压力真实单位/来源、相机粗外参、真实处理延迟仍由现场只读实验检查；本轮的软件验证及操作集中在README§13.17。单标签可见区是当前定位范围，遮挡期间惯性预测会漂移；没有全16标签地图、真实水下真值精度验收或自动控制。本次不新增这些实验前置条件。

### 13.16 就绪检查与锁定故障的可观测性（2026-11-09用户确认）

复用HippoFusion/FusionNode及上游Ekf，不增加节点或新的状态/控制话题。诊断通过已有`state/diagnostics`发出；只读快照与状态计算仍在同一ROS单线程执行器中访问，不增加锁或后台线程。

| 文件/函数 | 输入、内部状态及输出 |
|---|---|
| `hippo_fusion.h` / `FusionDiagnostics`、`diagnostics()` | 保存最近一次检查源时间、参与检查的视觉/压力时间、年龄、位置差m、姿态差rad、各项布尔检查和启动连续通过时间s；只读getter供ROS包装读取。初始误差NaN；节点重建时清空 |
| `hippo_fusion.cpp` / `updateReadiness()` | 输入有限EKF输出和原观测缓存，保持原READY判定，额外记录全部检查并选择第一项失败原因。首次初始化等待不再统一标作保持静止；初始化后的READY/DEGRADED/RECOVERING逻辑保留 |
| 同上 / `updateFilter()` | 每个10ms重采样窗口推动原库，有限输出计入filter_update_count；未就绪也保留诊断。未匹配压力、上游尚无输出和非有限结果分别标记 |
| 同上 / `pushImu()` | 记录相邻有效IMU源时间间隔，超过原imu_max_gap_s时保存首次故障时刻/间隔/原因，继续使用原锁定行为，不补缺失积分 |
| 同上 / `setVision()`、`setPressure()` | 故障后直接返回false，不再修改观测、首次故障或拒收计数；避免与冻结IMU时钟产生次生时间错误 |
| `fusion_node.cpp` / `publishDiagnostics()` | 每250ms读取快照，发布诊断版本2、实际误差/阈值、快照源时间及故障字段；角度由rad转换为deg展示。状态切换时打印数值摘要；初始化尚未通过时也可读取诊断 |
| `test_hippo_fusion.cpp`、`test_fusion_ros.cpp` | 720ms延迟下初始化前可见诊断，独立注入位置/角度差，检查过期观测、连续通过时间、故障后输入不会覆盖首因；ROS验证实际诊断话题和故障后无新状态 |

`filter_update_count`与ROS的`output_count`分离；故障后快照时间不前进，原始IMU接收诊断可以继续前进。`readiness_blocker`在锁定故障后保留上次检查原因，当前故障由顶层message/fault字段表示。对比当前融合与较早视觉的设计未在本批替换，误差包含延迟期间的运动，不将其标成同时间创新量或定位真值误差。部署、构造数据流例子与实际验证见README§13.18。

<a id="hippo-rl"></a>

## 14. Hippo 换装后的直接控制策略环境（2026-12-17 设计稿）

**12 月 18 日更新。** 下文自建 C++ 数值环境作为备选，尚未实施。当前优先用 Isaac Sim 现有任务学习训练与回放。后续可沿用此处的观测隔离、时间对齐、控制分配与交接对照，不要求在 Isaac Sim 里重复运行一套刚体积分。学习模块只需提取有助于控制的特征，无须输出显式动力学残差。

**范围。** 研究者选择直接设计 RL 环境，跳过单独的离线 NMPC 对照开发。首批要让训练器在一批独立数值艇上发动作、收反馈和奖励，跑完一趟再选定行重置。先验证环境，接着才训练网络。实艇八桨 PID 与这里的四输入仿真独立。本文记录设计，尚未新增实现或训练。

### 14.1 从一条真实的数值记录理解一次交互

先看已有 `hippo_prediction_demo` 的一次开环回放。输入数据来自 12 月 17 日的配重与阻力试算。这里只用来校验动力学、分配和时间索引。

| 时刻 | 已经知道什么 | 环境应做什么 |
|---|---|---|
| 第 32 拍，1.60 s | 名义与外移配重组的机体前向速度均为 0.221181 m/s，机体 z 轴角速度均为 0。给定相同参考时，普通策略输入应相同 | 例子中选择前向力 1.5 N、偏航力矩 0.035 N·m，另两轴力矩为零。此时不能读取第 33 拍反馈 |
| 从 1.60 到 1.65 s | 有本拍请求，分配器得出四桨推力与实际分配后的力和力矩 | 对两种艇用各自的动力学参数推进 0.05 s。把下一状态和 1.65 s 的参考配对，算本拍动作带来的奖励 |
| 第 33 拍，1.65 s | 两艇机体 z 轴角速度分别约 0.16040 与 0.09663 rad/s | 此时才可依据新反馈选择不同的下一个动作。仅凭当前角速度就能做出的反应属于普通反馈，需要另做保留与清除对照才知道准备历史有没有帮助 |

**复用边界。** 默认不引入 ROS、Gazebo、CasADi/IPOPT 或任何实艇发布器。构建时复用 [rov_control_core](../src/rov_control_core/CMakeLists.txt)，不在 Python 重写动力学。单艇用 [HippoDynamics](../src/rov_control_core/include/rov_control_core/prediction/hippo_dynamics.h) 和 [Rk4Predictor](../src/rov_control_core/include/rov_control_core/prediction/rk4_predictor.h)。状态沿用世界位置 3 项、机体到世界四元数 wxyz 4 项、机体系线速度和角速度各 3 项。世界 Z 向上，机体 X 前、Y 左、Z 上。输入 `RobotState` 的线速度在世界系，须由 `packState` 转换一次。积分内部的线速度已经在机体系。模型使用刚体惯量、线性阻尼、恒浮力和速度耦合，尚无附加质量惯性、真实桨滞后和融合延迟。模型外工况不能靠扩大参数采样冒充已有能力。

**已核的本机条件。** WSL Ubuntu 24.04 能识别 RTX 5080，本机有 CMake、GCC、Eigen、yaml-cpp、GTest、Python 3.12、NumPy 1.26.4、pybind11-dev 2.11.1。现有纯数学示例构建及四组测试通过。未在本次检查的系统 Python 和已有 uuv-cad 环境中发现 PyTorch。新环境的编译、吞吐量和 CUDA 训练均待实测。首批建议由 C++ 在 CPU 批量推进，先测实际耗时，再决定是否并行化。Python 只做训练端交互与后续 PyTorch 学习。

### 14.2 第一条任务和一次决策

**要学的是换装以后跟得准。** 首批交付让一组数值艇从同一入口直接跑变速 S 弯，先用给定动作验收环境。接着在同一环境训练两种策略，只有教师可以读到当次挂件参数，另一种只能看当前反馈、已知参考和上一拍命令。如果教师有稳定优势，就让学生用运动历史替代挂件真值。估准每一项物理参数不作为过关条件。

**为什么暂不把一半回合改成固定准备。** 同一段 2.5 s 机动再滑行 1.5 s，外移配重组与名义组的交接水平位置相差 1.09 cm，前向阻尼增加 40% 时相差 27.30 cm，接近初稿 30 cm 的失败线。用这套脚本混训会把追赶入口和利用准备信息混在一起。先在同一状态起跑，脚本留作动力学测试。接入准备时保持艇、时钟和挂件连续，按事先规定的目标返回任务入口，记录实际偏差和全部准备开销。保留与清除两组从同一实际快照分叉，另测直接出发。保持第一弯的目标和时间表固定。

**开发任务。** 初始世界位置 (2, 2, −0.5) m，姿态为单位四元数，速度和角速率为零。目标沿世界 X 正向 1.4 m，水平弦长的 12% 作横向控制点偏移比例。复用 `LinePathPlanner::plan` 和 `SplineReference::create`。开发种子取最短历时 7 s、参考速度上界 1 m/s、加速度上界 1.5 m/s²、航向角速度上界 8 rad/s，不加 jerk 限制。后者只是规划器的保守时长计算输入。按 `duration()` 的实际历时走完，再保持 1 s，到达或超过该时刻的首拍结束。换节奏时按实际历时区分，不能把相同轨迹算成多档。以上是数值开发假设。单条固定路线只检验交互。训练比较时独立改变实际起步偏差、参考形状和节奏，另留出未见组合，避免策略只学会按时刻回放动作。

| 环境传给谁 | 每一拍的内容 |
|---|---|
| 普通策略的 37 维输入 | 当前机体系的位置目标差 3、单位重力方向 3、目标航向减当前航向的正弦和余弦 2、机体系线速度与角速度各 3、向前看 0.25、0.50、1.00 s 各取目标相对当前位置的位移和目标速度共 18、上一拍归一化的分配后四轴命令 4、剩余时间占比 1。初次命令为零。所有预览向量都用当前机体系，越过终点按终点静止处理 |
| 单独给教师和训练时的价值网络 | 两个数分别表示横滚与偏航共同增加的惯量、前向阻尼增幅。首批采用显式指定的工况，名义、外移配重、增阻三组用于开发和复现，不充当未见挂件。普通策略无权读此通道、挂件编号、日志或未来反馈 |
| 策略给环境的 4 维动作 | 每轴范围 [−1, 1]，依次为前向力、横滚、俯仰和偏航力矩。按分配矩阵及单桨上限求各轴单独使用时的量程。最大油门幅值 0.4。组合请求超限时 `HippoAllocator::allocate` 同比缩小四桨。用 `achieved` 推进，逐桨推力和 `scale` 同步记日志。它是分配后的命令，尚无转速实测 |

**时序。** 第 k 拍只给当前观测。动作保持 0.05 s，经分配后 `Rk4Predictor::step` 做 4 个子步，得到下一拍状态。把它和下一拍的参考配对再计算奖励和终止。除上一拍命令和时间比例外，物理量先保持 SI 单位，训练阶段再用训练集统计量统一归一化。

**第一版奖励。** 健康步的水平距离误差、绝对深度误差、机体与竖直方向的倾角各按 `1 / (1 + (误差 / 尺度)²)` 给分，尺度暂为 0.15 m、0.10 m、20°，权重为 0.65、0.20、0.15。倾角由机体上轴与世界上轴夹角得到。加权和乘以 `1 − 0.02 U − 0.02 D − 0.05 (1 − s)`。U 是四桨推力相对单桨上限的均方值，D 是相邻拍推力差相对于两倍单桨上限的均方值，s 是分配缩放比。第一拍以前的推力为零。这样正常步得分非负，提前失败没有省下负奖励的好处。失败步改记 −5。权重和阈值只用于调试。

**结束和评价。** 水平误差超过 0.30 m、深度偏差超过 0.20 m、倾角超过 45° 或越出全浸没模型适用域时结束并记录原因。无效配置、非有限数据或积分数值错误应明确报错，停止使用该批样本。任务本身带剩余时间，按时跑完和失败都记 `terminated`，不估算后续价值。同拍失败优先。外部人为提前截断才记 `truncated`，从重置前的末观测估算后续价值。训练器取满一段数据时保留环境继续走。约定参照 [Gymnasium 的时限说明](https://gymnasium.farama.org/tutorials/gymnasium_basics/handling_time_limits/)，采用自有批量接口。

同时保留每拍参考、实际状态、原始请求、分配结果、误差、奖励分项和失败原因。汇总完成率、全程及第一弯的水平位置均方根误差、深度偏差、限幅比例。第一弯先按参考样条第 2 至第 4 段计，窗口与实船表现无关。失败的已走片段和完成者分列，不能凭提前退出来降低误差。是否达到论文精度要求由实际数据另判。

### 14.3 待确认的首批文件与调用关系

均相对 `ROV_Control/src/rov_control_core/`。首批无需安装 PyTorch。环境只接收明确的工况和动作。以后由训练器按种子生成工况表，环境不再随机抽第二次。

| 文件及接口 | 输入、内部状态和返回值 |
|---|---|
| 现有 `CMakeLists.txt` | 增加默认关闭的 `ROV_CORE_BUILD_RL`。开启时查找 Python 开发环境和 pybind11，仅给绑定所需库启用位置无关代码。生成环境库、Python 扩展与两组测试。保持现有纯数学库独立，不需要 ROS、NMPC 或 GPU |
| `rl/hippo_env.h` | 定义 `EpisodeSpec`（惯量增量、前向阻尼增幅、艇的实际初态、独立的参考起点与终点、曲线偏移比例、运动限制、任务最短历时及三个预览时距）、`Observation`（普通输入、独立工况）、`StepResult`（下一观测、奖励、终止标志、日志字段）与单艇 `HippoEnv`。单艇独立保存参考、积分器、分配器、13 维状态、拍号、上一拍分配命令和四桨推力、结束原因。使用双精度 |
| `rl/hippo_env.cpp` 的 `makeModelParams` | 用[名义回放配置](../src/rov_control_core/config/hippo_prediction_demo.yaml)的显式常量填充 `HippoModelParams`，再按规格同时增加横滚与偏航惯量、调整前向阻尼，返回完整参数。结构体默认质量和惯量为零，不能直接使用。逐拍回放测试用于发现两处参数不一致 |
| `rl/hippo_env.cpp` 的 `makeReference`、`reset` | 前者用独立指定的任务起终点、偏移比例、时长和运动限制生成样条，校验活动范围，返回参考或解释失败。后者用一份规格校验并构造本艇模型与积分器，调用前者和 `packState`，清除上一回合变量，调用 `observe` 返回首观测。非法规格不覆盖旧回合。准备与任务的交接不调用这个清空全回合的接口 |
| 同文件的 `observe`、`advancePhysical` | 前者读当前状态、拍号、参考和上一命令，打包两路观测，不推进时钟。后者把状态和归一化动作换成请求，调用分配器及积分器，返回候选下一状态和分配详情。动力学测试可直接调用后者，不受 S 弯失败线干扰 |
| 同文件的 `score`、`step` | 前者接收下一拍状态、同刻参考、上拍推力和本拍分配值，返回分项、误差和结束原因。后者检查回合及输入，顺序调用 `advancePhysical → score → observe`，每次成功只提交一拍。越出全浸没域时若积分器未给出有效下一状态，保留最后有效样本，单列失败时刻和无效标记，禁止复制为成功观测 |
| `rl/bindings.cpp` 的 `HippoBatch(n)`、`reset(ids, specs)`、`step(actions)` | 构造 n 条独立单艇。重置只更新指定行，返回这些行对应的两路观测。每次推进前统一校验无重复索引、形状、数值范围和所有行就绪，动作形状为 n 行 4 列。按行调用单艇函数，返回各行观测、奖励、两个结束标志与诊断数组。在 Python 边界返回有独立存储的 NumPy 数组，普通输入和奖励用 float32，原始物理日志用 float64。无自动重置。终止行须显式重置再推进，数值异常中断全批并重新初始化 |
| `test/test_hippo_rl.cpp` 与 `rl/smoke.py` | GTest 分别验证给定动作的三种工况、上一拍命令、分配限幅、时间配对、首尾参考、奖励方向、失败优先级和数值异常。参考数值随测试固定，标注来源，测试不依赖个人输出目录。Python 的 `main()` 生成固定规格表和动作，检验批量与单行结果、重复性、隔离、只重置结束行、终点观测存储和非法输入。最后报告机器、批量大小、推进步数及耗时 |

**交付时一起看。** 先复现 §14.1 两艇从相同观测到不同下一观测的过程，再从 Python 取一次批量结果，用其中一行解释奖励。另检查按期结束和提前失败能否区分。原有四组测试需继续通过。先以交互正确和可复现为准，给定动作走不完全程不等于训练失败。

**后续训练单独讲解。** 拟用 Python/PyTorch 实现 PPO。采样时保存网络选取的动作及其概率，分配器缩放后的值只进入物理推进和后续观测。价值网络估计从此刻起还能获得多少奖励，帮助判断这次选的动作比平常好多少。先用名义艇检查学不学得会，再在相同工况、预览和训练预算下比较教师与普通策略。只在教师中把工况压缩成特征交给动作网络，普通策略对应通道固定为零，二者价值网络训练时均可看工况。模型训练、依赖安装、历史编码、主动试探、实艇控制均不在首批。
