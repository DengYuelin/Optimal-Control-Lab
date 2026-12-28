# Optimal Control Lab

[课程目录 · Curriculum](docs/curriculum.md) · [符号约定 · Notation](docs/notation.md) · [课程图册 · Course map](docs/course-map.pdf) · [实验对照 · Experiment index](docs/experiment-index.md) · [赛车复现 · Racing guide](docs/racing-run.md) · [四章路线图 · Roadmap](docs/roadmap.md#overview) · [第四章部署实验设计](docs/deployment-roadmap.md)

**四章共 89 节。前三章 69 节已有讲义和可运行实验，第四章 20 节已定稿，尚未实现。** 从一条停车指令开始，先算出控制动作，再让仿真赛车自己定位、建图和竞速。最后撤去仿真器的等待，检查车在控制器还没算完时会执行哪条指令。

| 课程 | 任务 | 仓库内容 |
|---|---|---|
| [第一章 · 控制算法](docs/curriculum.md#algorithms) | 从小车、单摆和倒立摆到三维四旋翼，比较模型误差、约束与学习控制。 | 23 节讲义与 MATLAB 实验 |
| [第二章 · 赛车部署](docs/curriculum.md#deployment) | 将控制器移植到 C++，在 F1Tenth-INI 中检验延迟、定位误差与抓地力变化。 | 20 节讲义、MATLAB 对照与赛车实验 |
| [第三章 · 从赛车定位到自主规划](docs/curriculum.md#autonomy) | 沿用同一辆车，从激光扫描、IMU 和轮速出发，逐步走向自主探索、建图与竞速。 | 26 节讲义、MATLAB 实验与连续整车验收 |
| [第四章 · 从同步仿真到机器人实时部署](docs/curriculum.md#realtime) | 让赛车独立推进，比较控制器迟到时的接管、恢复，以及独立 C++ 与 ROS 2 的表现。 | 20 节大纲与对照实验设计 |

**Four chapters, 89 lessons.** Chapters 1–3 include 69 runnable labs on control, racing, state estimation, SLAM and planning. The [20-lesson outline for Chapter 4](docs/curriculum.md#realtime) covers asynchronous execution, fault recovery, autonomous racing with MPCC, LMPC and a trained policy, and a ROS 2 deployment comparison. Chapter 4 has no runnable labs yet.

## 从第一章开始 · Start here

在 MATLAB 中把仓库根目录设为当前文件夹。1.1–1.3 共用[同一辆小车](+lab/+examples/cart_setup.m)，1.4–1.7 使用[同一个单摆](+lab/+systems/pendulum.m)，1.8–1.12 沿用[小车倒立摆的起摆参考](+lab/+cartpole/reference.m)。1.13–1.14 建立三维四旋翼模型，1.15–1.19 和 1.21–1.22 使用[同一条三维通道](+lab/+flight/path.m)，1.20 和 1.23 回到最初的小车。每节都可独立运行，直接输入入口名会打开图窗并打印对照表。

| 教材与讲义 | MATLAB 入口 | 要验证的问题 |
|---|---|---|
| [1.1　限时停车与 LQR](docs/lesson-1.1.md) | [`chapter1_01.m`](chapter1_01.m) | 只给 0.8 s，车离线更近时是否已经停稳？ |
| [1.2　跟车与抗恒力](docs/lesson-1.2.md) | [`chapter1_02.m`](chapter1_02.m) | 前馈和积分分别能消除哪种偏差？ |
| [1.3　读数不等于位置](docs/lesson-1.3.md) | [`chapter1_03.m`](chapter1_03.m) | 编码器能否区分车偏了和表偏了？同一读数为何会给出两种指令？ |
| [1.4　自由摆的能量](docs/lesson-1.4.md) | [`chapter1_04.m`](chapter1_04.m) | 电机没有出力，模拟的单摆为何能越过顶部？ |
| [1.5　沿起摆轨迹纠偏](docs/lesson-1.5.md) | [`chapter1_05.m`](chapter1_05.m) | 直立点的增益能否管整个起摆？电机限幅后还能恢复吗？ |
| [1.6　一拍动作的长期影响](docs/lesson-1.6.md) | [`chapter1_06.m`](chapter1_06.m) | 首拍力矩为零，总代价对它的导数为什么不为零？ |
| [1.7　自己求起摆动作](docs/lesson-1.7.md) | [`chapter1_07.m`](chapter1_07.m) | iLQR 与 DDP 从相同的第一步出发，什么时候开始不同？ |
| [1.8　起摆与接管](docs/lesson-1.8.md) | [`chapter1_08.m`](chapter1_08.m) | 摆角相同，角速度不同。此时让 LQR 接管，小车要跑多远？ |
| [1.9　杆长辨识](docs/lesson-1.9.md) | [`chapter1_09.m`](chapter1_09.m) | 下一拍预测不准，先减小积分步长还是重估杆长？ |
| [1.10　用力越大，波动越大](docs/lesson-1.10.md) | [`chapter1_10.m`](chapter1_10.m) | 控制器少用力和滤波器修正读数，各能解决什么问题？ |
| [1.11　未知残差与 GP-iLQG](docs/lesson-1.11.md) | [`chapter1_11.m`](chapter1_11.m) | GP 预测得更准，闭环代价一定会下降吗？ |
| [1.12　何时改计划？](docs/lesson-1.12.md) | [`chapter1_12.m`](chapter1_12.m) | 受推后重新求解和缩短预测窗口，效果有何不同？ |
| [1.13　四个桨能控制什么？](docs/lesson-1.13.md) | [`chapter1_13.m`](chapter1_13.m) | 侧飞时，保持悬停推力会掉多少高度？ |
| [1.14　怎样表示姿态误差？](docs/lesson-1.14.md) | [`chapter1_14.m`](chapter1_14.m) | 同一个姿态换个四元数符号，为什么动作变了？ |
| [1.15　给了路径就能飞吗？](docs/lesson-1.15.md) | [`chapter1_15.m`](chapter1_15.m) | 把同一路径的飞行时间减半，哪些桨会超限？ |
| [1.16　惩罚和约束](docs/lesson-1.16.md) | [`chapter1_16.m`](chapter1_16.m) | 已经限制推力，为什么还会飞出通道？ |
| [1.17　怎样解有约束的问题？](docs/lesson-1.17.md) | [`chapter1_17.m`](chapter1_17.m) | 局部 QP 可行，推演到非线性模型上还可行吗？ |
| [1.18　只迭代一次行吗？](docs/lesson-1.18.md) | [`chapter1_18.m`](chapter1_18.m) | 突遇侧风，收到观测之后还有多少工作要做？ |
| [1.19　只靠仿真选动作](docs/lesson-1.19.md) | [`chapter1_19.m`](chapter1_19.m) | 增加采样数，是否每次都能找到安全动作？ |
| [1.20　谁来检查动作？](docs/lesson-1.20.md) | [`chapter1_20.m`](chapter1_20.m) | 满足连续时间制动条件，指令保持 400 ms 后还安全吗？ |
| [1.21　允许自己决定进度](docs/lesson-1.21.md) | [`chapter1_21.m`](chapter1_21.m) | 换掉固定时刻表，逆风时能否更快穿过通道？ |
| [1.22　第二次飞能学到什么？](docs/lesson-1.22.md) | [`chapter1_22.m`](chapter1_22.m) | 同一次飞行中，哪些信息能改进模型，哪些能评价未来？ |
| [1.23　能直接学动作吗？](docs/lesson-1.23.md) | [`chapter1_23.m`](chapter1_23.m) | 策略的平均动作相同，实际回报为什么仍会不同？ |

[第一章综合练习](docs/chapter1-review.md)用 1.21 的第 7 条仿真记录，排查预测在界内、执行却越界的原因。

```matlab
chapter1_01
[r,fig] = chapter1_02(); disp(r.summary)
[s,f] = chapter1_03(); disp(s.bayes.scores)
[swing,f] = chapter1_05(); disp(swing.summary)
lab.examples.replay_pendulum(swing)          % Play, pause and seek in 1.4, 1.5 or 1.7
[cart,f] = chapter1_08(); disp(cart.summary)
lab.cartpole.replay(cart)                    % Replay the selected run in 1.8 to 1.12
[flight,f] = chapter1_15(); lab.quad.replay(flight)
[pair,f] = chapter1_21(); lab.flight.replay(pair,[4 6])
book = run_lab("1." + string(1:23),"results/chapter1"); % export without opening windows
```

Use string IDs from one chapter per call. `run_lab("1.10")` runs the motor noise experiment, while `run_lab("1.1")` runs the stopping task. Each result keeps its lesson number within the chapter. For example, `cars = run_lab("2.10")` puts the sampling experiment in `cars{10}`. Numeric IDs 1–8 select the original Chapter 1 experiments, so `run_lab(3)` still runs the pendulum.

## 第二章 · Racing in F1Tenth-INI

在 Windows 的 MATLAB 打开仓库根目录。随课数据包含 C++ 在 INI 中实测的动作与轨迹。只查看对照、复算误差或回放无需启动 WSL。修改控制器、编译和重跑整车仿真时使用 [WSL 复现指南](docs/racing-run.md)。

```matlab
chapter2_01                                  % 两档速度的动画，空格暂停
r = chapter2_02(); disp(r.port)              % 核对移植，再看两次碰墙
lab.racing.replay(r,'on','',0.72)
cars = run_lab("2." + string(1:20),"results/chapter2");
disp(cars{20}.factors)                       % 同一场景，依次撤销一项变化
```

| 教材与讲义 | MATLAB 入口 | 对照实验 |
|---|---|---|
| [2.1　把循迹写成控制问题](docs/lesson-2.1.md) | [`chapter2_01.m`](chapter2_01.m) | 给定中线，冻结 PID，按相同里程比较两档速度。 |
| [2.2　逐拍移植到 C++](docs/lesson-2.2.md) | [`chapter2_02.m`](chapter2_02.m) | 重放 630 拍，核对指令、投影与控制器记忆，再换车。 |
| [2.3　命令什么时候生效？](docs/lesson-2.3.md) | [`chapter2_03.m`](chapter2_03.m) | 分开测试积分步长、接口收发、控制周期和传输延迟。 |
| [2.4　什么时候需要轮胎模型？](docs/lesson-2.4.md) | [`chapter2_04.m`](chapter2_04.m) | 同一转向脉冲下核对几何、线性和饱和轮胎的预测。 |
| [2.5　把误差反馈装上车](docs/lesson-2.5.md) | [`chapter2_05.m`](chapter2_05.m) | 固定增益、加前馈、按车速和里程更新增益。 |
| [2.6　定位只能给估计值](docs/lesson-2.6.md) | [`chapter2_06.m`](chapter2_06.m) | 同为 2 cm 的抖动与偏置，分别怎样影响指令？ |
| [2.7　刹车和转向一起算](docs/lesson-2.7.md) | [`chapter2_07.m`](chapter2_07.m) | 联合优化转向与制动，部署 iLQR 和 iLQG。 |
| [2.8　预测满足边界吗？](docs/lesson-2.8.md) | [`chapter2_08.m`](chapter2_08.m) | 从软惩罚到显式边界，区分违规、无解与碰墙。 |
| [2.9　求解器怎么部署？](docs/lesson-2.9.md) | [`chapter2_09.m`](chapter2_09.m) | 对照手写与自动微分，生成 C 代码，测 SQP 和 RTI。 |
| [2.10　把采样放进同一预算](docs/lesson-2.10.md) | [`chapter2_10.m`](chapter2_10.m) | 把 MPPI 与导数法放在同一模型与计算期限下。 |
| [2.11　解没来或不可用](docs/lesson-2.11.md) | [`chapter2_11.m`](chapter2_11.m) | 按故障类型拒发、保持、制动，检查恢复。 |
| [2.12　按时也可能有危险](docs/lesson-2.12.md) | [`chapter2_12.m`](chapter2_12.m) | 用 CBF-QP 检查制动余量、延迟和接管。 |
| [2.13　参考还是可行的吗？](docs/lesson-2.13.md) | [`chapter2_13.m`](chapter2_13.m) | 从地图得到基准，只换路面、模型或速度计划。 |
| [2.14　偏离赛线一定是错吗？](docs/lesson-2.14.md) | [`chapter2_14.m`](chapter2_14.m) | 给 MPCC 走线自由，比较已知与隐藏附着。 |
| [2.15　同一份 GP 放在哪里？](docs/lesson-2.15.md) | [`chapter2_15.m`](chapter2_15.m) | 固定 GP，比较离线与滚动求解，另测小型残差网络。 |
| [2.16　成功圈能否和 GP 互补？](docs/lesson-2.16.md) | [`chapter2_16.m`](chapter2_16.m) | 检查历史能否沿用，再组合 GP 与 LMPC。 |
| [2.17　训练策略并移植](docs/lesson-2.17.md) | [`chapter2_17.m`](chapter2_17.m) | 三种训练条件，逐拍核对 JAX 和 C++，再跑整圈。 |
| [2.18　策略与 MPC 如何分工？](docs/lesson-2.18.md) | [`chapter2_18.m`](chapter2_18.m) | 策略给速度与直接给动作，分别开关安全过滤。 |
| [2.19　第一次和练习后谁能跑完？](docs/lesson-2.19.md) | [`chapter2_19.m`](chapter2_19.m) | 对照首次与等量练习后的完赛、有效圈时和侧滑。 |
| [2.20　还有哪些场景会失败？](docs/lesson-2.20.md) | [`chapter2_20.m`](chapter2_20.m) | 主动找反例，冻结回归场景，另用独立抽样估计失败率。 |

[章末检验](docs/chapter2-review.md)用一次撞墙来检查定位偏差、路面、指令时序和求解时间。每次调用 `run_lab` 只选同一章的节号。例如 `cars = run_lab("2.10")` 把结果放在 `cars{10}`，本章其余单元留空。

**Migration.** The current lessons use `chapter2_01` through `chapter2_20`. Old scripts that previously called the 16 racing examples by filename should use `experiment2_01` through `experiment2_16` to reproduce those examples.

## 第三章 · From localization to autonomous racing

[第三章](docs/curriculum.md#autonomy)从[第二章的一次碰墙](docs/chapter2-review.md)开始。17.20 s，策略已请求制动，赛车收到的却是加速指令。先查这一拍，再看定位结果怎样从传感器读数中得到。

| 教材与讲义 | MATLAB 入口 | 对照实验 |
|---|---|---|
| [3.1　控制器当时知道什么？](docs/lesson-3.1.md) | [`chapter3_01.m`](chapter3_01.m) | 复盘 2.20，分别去掉横向偏置和一拍指令延迟。 |
| [3.2　传感器装在车上哪里？](docs/lesson-3.2.md) | [`chapter3_02.m`](chapter3_02.m) | 用碰墙前 40 帧激光扫描，分别错开安装角与时间戳，检查墙面重影。 |
| [3.3　什么量可以直接测？](docs/lesson-3.3.md) | [`chapter3_03.m`](chapter3_03.m) | 重放 2.4 的四组转向，比较直接用指令和先估计轮角得到的航向。 |
| [3.4　只靠自己能推多远？](docs/lesson-3.4.md) | [`chapter3_04.m`](chapter3_04.m) | 回到 17.40 s 的事故记录，对比轮式里程计与惯性推算的漂移。 |
| [3.5　几种读数不一致时信谁？](docs/lesson-3.5.md) | [`chapter3_05.m`](chapter3_05.m) | 用 3.4 的轮速、陀螺和模拟位姿观测，比较只估位姿与同时估计零偏和比例误差。 |
| [3.6　现在才收到上一拍的观测](docs/lesson-3.6.md) | [`chapter3_06.m`](chapter3_06.m) | 给 3.5 的位姿包加入乱序和跳变，比较到达即用、回退重算和创新门控。 |
| [3.7　同一辆车装了多枚 IMU，可以直接取平均吗？（讨论）](docs/lesson-3.7.md) | [`chapter3_07.m`](chapter3_07.m) | 在同一段直道和入弯运动上模拟两枚 IMU，检查安装、对时、共同噪声和断路。 |
| [3.8　激光扫到的墙能校正漂移吗？](docs/lesson-3.8.md) | [`chapter3_08.m`](chapter3_08.m) | 对照帧间和地图 ICP，遮住远处回波，检查直道上哪个方向最容易失去约束。 |
| [3.9　不知道车在哪个弯怎么办？](docs/lesson-3.9.md) | [`chapter3_09.m`](chapter3_09.m) | 比较局部 ICP、全图粒子滤波与失配后重定位，再把估计送回 2.6 的 C++ 控制器。 |
| [3.10　眼前哪些地方能走？](docs/lesson-3.10.md) | [`chapter3_10.m`](chapter3_10.m) | 重放碰墙前的扫描，把最远光束与留足车身宽度的通道作对照。 |
| [3.11　看不到弯后，第一拍怎么选？](docs/lesson-3.11.md) | [`chapter3_11.m`](chapter3_11.m) | 五次 C++ 无图驾驶，分别改变选弧评分和视距限速，再逐拍核对 MATLAB 输出。 |
| [3.12　边开边拼图为什么有两道墙？](docs/lesson-3.12.md) | [`chapter3_12.m`](chapter3_12.m) | 用同一组首圈扫描比较里程计叠图与局部子图匹配，再撤掉人为陀螺零偏。 |
| [3.13　这里是起点，还是另一个相似的弯？](docs/lesson-3.13.md) | [`chapter3_13.m`](chapter3_13.m) | 验证回环并重建地图，比较无回环、正确回环、误回环及鲁棒损失。 |
| [3.14　地图修正后，车为什么突然打方向？](docs/lesson-3.14.md) | [`chapter3_14.m`](chapter3_14.m) | 固定交接时刻，比较保留连续坐标系、只修正位姿和同步变换短参考。 |
| [3.15　地图闭合就能提速吗？](docs/lesson-3.15.md) | [`chapter3_15.m`](chapter3_15.m) | 从回环修正后的栅格提取闭合基线，和原图比较接缝、左右宽度与外扩车身净空。 |
| [3.16　走得短就跑得快吗？](docs/lesson-3.16.md) | [`chapter3_16.m`](chapter3_16.m) | 中线、短线和低曲率线都按 1.6 m/s 跟踪，比较三次 C++ 闭环的用时、误差与饱和。 |
| [3.17　下一弯要求减速，应该从哪里刹车？](docs/lesson-3.17.md) | [`chapter3_17.m`](chapter3_17.m) | 在同一条赛线上对照逐点限速、双向传播和漏掉接缝，再降低附着系数。 |
| [3.18　计划交给控制器时还缺什么？](docs/lesson-3.18.md) | [`chapter3_18.m`](chapter3_18.m) | 保持车辆输入相同，检查非均匀采样、跨圈查表与失效的参考包。 |
| [3.19　原赛线被挡，地图上还有路吗？](docs/lesson-3.19.md) | [`chapter3_19.m`](chapter3_19.m) | 在自建图中用激光发现路障，比较二维 A* 的折线、三种平滑结果和封路停车。 |
| [3.20　地图上有路，赛车转得过去吗？](docs/lesson-3.20.md) | [`chapter3_20.m`](chapter3_20.m) | 在同一发卡弯比较 A* 与 Hybrid A*，用同一控制器跑三档速度并检查能否接回赛线。 |
| [3.21　多出来的一团点，真是前车吗？](docs/lesson-3.21.md) | [`chapter3_21.m`](chapter3_21.m) | 比较单帧残差与多帧跟踪，检查墙角误报、静止目标和漏检。 |
| [3.22　等我开到弯心，前车会在哪里？](docs/lesson-3.22.md) | [`chapter3_22.m`](chapter3_22.m) | 在直道、弯道与遮挡下，比较两种预测的误差和整车覆盖率。 |
| [3.23　前车突然减速，什么时候要收油？](docs/lesson-3.23.md) | [`chapter3_23.m`](chapter3_23.m) | 给两种跟车策略同一段急刹，检查时距、排队指令与制动余量。 |
| [3.24　什么时候能超，什么时候该放弃？](docs/lesson-3.24.md) | [`chapter3_24.m`](chapter3_24.m) | 比较只跟车、一次决定和逐拍复查，记录退出超车的时刻和实际净空。 |
| [3.25　跑慢了，问题出在哪一层？](docs/lesson-3.25.md) | [`chapter3_25.m`](chapter3_25.m) | 空场逐项替换定位、地图与限速，再对齐前车横移时的观测、预测、决策与执行。 |
| [3.26　从陌生赛道出发，能否自主竞速？](docs/lesson-3.26.md) | [`chapter3_26.m`](chapter3_26.m) | 从静止起步建图，不重置车辆，用同一地图跑空场、静态路障、慢车与漏帧恢复。 |

```matlab
sensing = run_lab("3." + string(1:4));
poses = run_lab("3." + string(5:9));
lap = run_lab("3." + string(10:14));
disp(lap{11}.summary)             % 五次无图驾驶
disp(lap{13}.summary)             % 回环约束如何改变轨迹
disp(lap{14}.summary)             % 坐标系切换后的转向
disp(poses{9}.summary)            % 六次从不同地点开始定位
disp(poses{9}.tracking)           % 2.6 控制器的四次独立闭环
incident = sensing{1};
disp(incident.focus)
lab.racing.replay_benchmark(incident.pair,'on','',incident.focus.t)
```

这 26 节都能在 MATLAB 离线运行。3.1–3.4 从旧日志追到传感器读数，3.5–3.7 在同一段运动上单独改变标定误差和测量时序。3.8–3.9 使用从起步到碰墙的 436 帧激光。要重跑仿真，请看[传感器采集](docs/racing-run.md#sensing)与[闭环复现](docs/racing-run.md#localization)。

[3.10](docs/lesson-3.10.md) 把碰撞前的扫描画成局部栅格。[3.11](docs/lesson-3.11.md) 撤掉地图和中线，C++ 赛车靠激光与轮速在 47.00 s 完成首圈。用这趟车的[随课记录](data/RCA2/explore/)重放 SLAM，观察轨迹怎样漂移、何时确认回到起点，以及修正地图时怎样保持转向连续。重跑五组仿真见[首圈采集](docs/racing-run.md#explore)。

[3.15](docs/lesson-3.15.md) 从首圈建出的栅格恢复闭合基线。[3.16–3.18](docs/curriculum.md#s3-16) 依次选择走线、规划速度、核对控制器收到的参考。[3.19](docs/lesson-3.19.md) 给原赛线加上静态路障，[3.20](docs/lesson-3.20.md) 对比两种搜索结果在同一处发卡弯的表现。[复现实验](docs/racing-run.md#planning)包含三次整圈与六次局部 C++ 闭环。

```matlab
plans = run_lab("3." + string(15:20));
disp(plans{16}.summary)       % 三条赛线的 INI 结果
disp(plans{19}.geometry)      % 平滑过度后，车身还放得下吗？
disp(plans{20}.summary)       % 同一弯道的六次闭环
```

[3.21–3.24](docs/curriculum.md#s3-21) 在自建图上加入一辆前车。先判断连续几帧激光是否来自同一辆车，再看前车刹车或横移时，自车何时该退出超车。[复现说明](docs/racing-run.md#traffic)包括 MATLAB 本地实验与六组 INI 逐拍联调。

```matlab
traffic = run_lab("3." + string(21:24));
disp(traffic{23}.summary)       % 12 组跟车对照
disp(traffic{24}.decision)      % 放弃超车前的四拍
lab.racing.replay_traffic(traffic{24}.runs{5},traffic{24}.runs{6},0.80)  % 空格播放，左右键逐拍
disp(lab.racing.traffic_ini())  % 由随课记录重新生成扫描并核对每拍指令
```

All 26 labs run offline in MATLAB. Replay the 2.20 incident at 17.20 s, or inspect 3.9 to compare blind localization on six recorded windows with four closed-loop [C++ tracking runs](docs/racing-run.md#localization). For the first lap without a map, [rerun the C++ driver](docs/racing-run.md#explore) or use the bundled scans to replay SLAM and test the frame change in MATLAB.

### 第三章验收 · End-to-end evaluation

[3.25](docs/lesson-3.25.md) 先用配对实验区分定位、地图、规划与指令延迟。[3.26](docs/lesson-3.26.md) 再从静止启动，让赛车自己建图，连续跑完不同任务。先查[整章验收表](docs/chapter3-review.md)，再看[如何重采](docs/racing-run.md#mission)。

```matlab
finish = run_lab("3." + string(25:26));
disp(finish{25}.effects)      % 每次只改变一个因素
disp(finish{26}.summary)      % 完赛、接触、有效圈时和净空
disp(finish{26}.changes)      % 哪一拍开始提速、绕行或恢复
failed = chapter3_26(false,"sparse");
disp(failed.summary)          % 相同赛道，前方回波较稀，第四圈没有有效圈时
```

随课记录中，车辆在 47.00 s 确认回环，随后用自建图定位、规划并完成其余五圈。空场基准圈用时 57.12 s，提速后为 42.58 s。静态路障和慢车由仿真端叠加到激光观测中。默认运行逐拍复算记录，修改控制律后需要[重跑闭环](docs/racing-run.md#mission)。

## 第四章 · From synchronous simulation to real-time deployment

[20 节大纲](docs/curriculum.md#realtime) · [四章路线图](docs/roadmap.md#realtime) · [部署实验设计](docs/deployment-roadmap.md) · [章末验收方案](docs/deployment-roadmap.md#acceptance)

**建图多花 120 ms，这三拍谁在开车？** 3.26 的赛车在首次确认回环时车速约为 2.36 m/s。若保持这个速度，三拍就会前进约 28 cm。第四章计划在同一处注入阻塞，比较仿真等待和车辆继续行驶时的动作与位移。28 cm 是匀速估算，实际位移留给实验测量。

| 节次 | 任务 | 对照时看什么 |
|---|---|---|
| [4.1–4.4](docs/curriculum.md#s4-1) | 让物理时钟独立推进 | 区分求解耗时、传输排队、观测年龄和额外迟到。 |
| [4.5–4.8](docs/curriculum.md#s4-5) | 在 WSL 运行独立 C++ 系统 | 从已知地图到无图起步，检查后台建图期间的驾驶与地图交接。 |
| [4.9–4.12](docs/curriculum.md#s4-9) | 在故障中接管和恢复 | 主线程挂起、定位错锁或节点重启后，谁有权下发指令？ |
| [4.13–4.16](docs/curriculum.md#s4-13) | 用现成框架重训策略，再在 C++ 推理 | MPCC、LMPC 和策略用相同的自建图与定位，自主选线、选速。先比完赛与接管，再比圈时和迟到。 |
| [4.17–4.20](docs/curriculum.md#s4-17) | 将同一 C++ 核心接入 ROS 2 | 三种控制器各跑两种部署方式，分开量控制方法和通信调度的影响。 |

前三章的复现流程保持不变。第四章全程采用软件在环，ROS 2 只用于章末对照。当前可从 [3.26 的原始记录](docs/lesson-3.26.md)开始复盘。

## 原实验 · Original experiments

以下 24 个原实验保留原编号。例如，旧入口 [`chapter08.m`](chapter08.m) 现在调用教材 1.12 的 [`chapter1_12.m`](chapter1_12.m)。其他对应关系见[实验对照表](docs/experiment-index.md)。

The tables and commands below use the original experiment IDs. Use the [experiment index](docs/experiment-index.md) to find existing materials for each lesson. The 24 original experiments include MATLAB examples and analyses, with racing logs for completed laps, collisions, timeouts and practice runs.

| Experiment ID | Scope | Available materials |
| --- | --- | --- |
| 1.1–1.7 | Linear feedback, state estimation, trajectory optimization and GP-iLQG | MATLAB examples and tests available |
| 1.8 | Receding-horizon control with iLQR and GP-iLQG | MATLAB demo and tests available |
| [2.1](docs/experiment-2.1.md) | PID centreline tracking on RCA2 | [MATLAB](experiment2_01.m), [C++](racing/lesson21/controller.cpp) and [INI comparison](docs/experiment-2.1-comparison.png) available |
| [2.2](docs/experiment-2.2.md) | Steering dynamics, sample period, delay and missed deadlines | [MATLAB experiments](experiment2_02.m) and [C++ / INI timing comparison](docs/experiment-2.2-timing.png) available |
| [2.3](docs/experiment-2.3.md) | Dynamic bicycle, tyre forces and yaw-rate prediction | [MATLAB](experiment2_03.m), [C++ predictors](racing/lesson23/dynamics.hpp) and [INI results](docs/experiment-2.3-dynamics.png) available |
| [2.4](docs/experiment-2.4.md) | Path-error feedback, steering feedforward and TVLQR | [MATLAB](experiment2_04.m), [C++](racing/lesson24/controller.cpp) and [INI results](docs/experiment-2.4-tracking.png) available |
| [2.5](docs/experiment-2.5.md) | Noisy observations, bias and steering effort | [MATLAB experiments](experiment2_05.m) and [INI observations](docs/experiment-2.5-noise.png) |
| [2.6](docs/experiment-2.6.md)–[2.8](docs/experiment-2.8.md) | iLQR, iLQG, [tracking MPC](docs/experiment-2.7.md) and deadlines | [MATLAB solver](+lab/+racing/opt_solve.m) and [C++ controller](racing/advanced/controller.hpp) |
| [2.9](docs/experiment-2.9.md)–[2.11](docs/experiment-2.11.md) | Map-based planning, [braking](docs/experiment-2.10.md) and MPCC | [MATLAB](+lab/+racing/lap_plan.m) and [C++ planner](racing/lesson29/lap_plan.hpp) |
| [2.12](docs/experiment-2.12.md)–[2.14](docs/experiment-2.14.md) | GP-iLQG, GP-MPC, [LMPC](docs/experiment-2.13.md) and their combinations | [Learning from estimated states](racing/advanced/learning.py) and [four-way comparison](docs/experiment-2.14-results.png) |
| [2.15](docs/experiment-2.15.md)–[2.16](docs/experiment-2.16.md) | SAC and held-out surfaces | [Python training](docs/sac-notes.md), [C++ inference](racing/lesson215/policy.hpp) and [nine methods on two surfaces](docs/experiment-2.16-results.png) |

## Run the MATLAB experiments

Open this repository root as the MATLAB Current Folder. The `+` folders are MATLAB namespaces. For example, `+lab/+control/discrete_lqr.m` is called as `lab.control.discrete_lqr`. Leave the folders intact. No path setup is needed.

```matlab
runthis                          % Original six-panel double-integrator demo
[r,fig] = chapter04();           % Inspect one original experiment
disp(r.scores)
book = run_lab([3 4]);           % Run a pair and inspect book{3}, book{4}
```

### Racing experiment 2.1 · PID tracking

Run the same steering PID at 1.2 and 2.4 m/s. The animation compares two independent runs on one clock. The three plots use distance along the centreline, so each bend lines up. Press Space to pause, resume or replay. The arrow keys move by one control period.

```matlab
experiment2_01                       % simulate and animate
[r,fig] = experiment2_01('off');      % skip playback
disp(r.summary)
delete(fig)
lab.racing.replay(r)              % replay without simulating again
lab.racing.replay(r,'off','RCA2.mp4')  % optional MPEG-4 export
[ini,fig] = lab.racing.compare_ini();   % verify bundled F1Tenth-INI traces
disp(ini.summary)
lab.racing.replay(ini)                 % inspect real steering vs command
```

The [experiment notes](docs/experiment-2.1.md) explain the rear-axle convention, gain selection and spatial scoring. The [map and centreline](data/RCA2/) come from F1Tenth-INI and include the [upstream license](data/RCA2/LICENSE). This example runs in MATLAB alone. Use `run_lab(1:8)` for the eight original Chapter 1 experiments.

Both ideal runs finish. With the same gains, the INI car hits a wall at 39.47 m at the lower target speed and before scoring begins at the higher speed. For a fresh run in the prepared WSL environment, call `lab.racing.export_case()` in MATLAB, then `wsl.exe -d Ubuntu-24.04 --exec bash racing/lesson21/run.sh compare` in PowerShell from the repository root. The runner verifies both reference traces before starting the simulator. Use `lab.racing.compare_ini('results/lesson-2.1')` to inspect the new runs.

### Racing experiment 2.2 · Steering and timing

Keep the PID gains fixed. First replay the actuator from the recorded steering commands. Then change the control period and see which car reaches the finish. The [experiment notes](docs/experiment-2.2.md) includes the experiment matrix and WSL reproduction steps.

```matlab
[r,fig] = experiment2_02();           % use the bundled INI records
lab.racing.replay(r.pairs(1))      % 20 vs 40 ms, both at 1.2 m/s
lab.racing.replay(r.pairs(2))      % repeat at 2.4 m/s
disp(r.yaw)                        % measured vs predicted yaw rate
```

### Racing experiment 2.3 · Tyre dynamics

At 0.50 s the wheels point right while the car still turns left. Compare a geometric prediction with two tyre models. The [experiment notes](docs/experiment-2.3.md) separates prediction on recorded inputs from tracking with each model in the feedback loop.

```matlab
[r,fig] = experiment2_03();                    % bundled INI data
lab.racing.play_dynamics(r,'on','',.50)     % Space to play, arrow keys to step 10 ms
disp(r.yaw)                                 % track yaw-rate RMSE
disp(r.pulses)                              % independent steering reversals
disp(r.closed)                              % frozen PID, four plants
```

### Racing experiment 2.4 · Feedback gains

Can the same gain handle twice the speed? Keep the speed PI and 40 ms clock fixed. [Compare](docs/experiment-2.4.md) a change in feedback, the addition of steering feedforward, and gains designed for the speed and each bend.

```matlab
[r,fig] = experiment2_04();                 % bundled runs, no simulator required
lab.racing.replay(r.pairs(2))            % PID vs TVLQR at 2.4 m/s
lab.racing.replay(r.feedforward(2))      % same gain, without / with feedforward
lab.racing.replay(r.gains(2))            % speed-matched LQR vs TVLQR
disp(r.straight)                         % what the quadratic cost rewards
disp(r.ini)                              % measured results by speed and controller
```

### Racing experiments 2.5–2.16 · Recorded runs

Each experiment opens a results figure. Start with the [racing guide](docs/racing-run.md) for the 16 original racing entry points. Run these examples from the repository root. They use the bundled logs and do not launch the simulator.

```matlab
r = experiment2_05();                        % noisy localization and controller design
r = experiment2_12();                        % refit a GP and test it on a separate lap
disp(r.quality)
r = experiment2_16();                        % first attempt vs matched practice
disp(r.summary)
lab.racing.replay_benchmark(r.pair)       % Space to pause, arrows to step by 40 ms
```

To drive the simulator with a modified controller, follow the [WSL steps](docs/racing-run.md#advanced). Pass `'results/advanced'` as the second argument to experiments 2.6–2.16 to read the resulting logs, for example `r = experiment2_16('on','results/advanced');`. See the notes on [solving a local problem](docs/solver-notes.md), [building a line from the map](docs/planning-notes.md) and [training SAC](docs/sac-notes.md).

## What changes in each original Chapter 1 experiment?

| Run | Question | Compare |
| --- | --- | --- |
| [chapter01](chapter01.m) | How hard should the cart push? | Sampled continuous and discrete LQR, a deadline, feedforward, integral feedback and LQG |
| [chapter02](chapter02.m) | What if only position is measured? | Finite differences, Kalman estimates and a hidden encoder offset |
| [chapter03](chapter03.m) | Can one gain follow the whole swing? | Saturated balance, a fixed upright gain and TVLQR on a pendulum |
| [chapter04](chapter04.m) | Who supplies the reference torque? | iLQR and DDP from the same initial guess |
| [chapter05](chapter05.m) | What if the model has the wrong length? | Nominal cart-pole, length identified from transitions and known plant |
| [chapter06](chapter06.m) | What if stronger commands have more scatter? | Deterministic, additive, calibrated and misspecified iLQG designs, then noisy sensing and EKF |
| [chapter07](chapter07.m) | What can we learn from execution? | GP-iLQG with a known motor law and Extension 1 with learned process covariance |
| [chapter08](chapter08.m) | What does replanning add to feedback? | A fixed policy, a shared deadline and a moving prediction window on the same cart-pole |

Each experiment returns results and a figure. Pass `'off'` to create a hidden figure and call `delete(fig)` after inspecting it. To export all eight plots to a fresh folder, use

```matlab
out = tempname;
book = run_lab(1:8,out);
disp(book{7}.baseline.summary)
disp(book{7}.calibration)
disp(book{8}.summary)
```

## Reading trajectories and feedback gains

In Chapter 1, `X(:,k)` holds the state before command $k$. A trajectory has $N$ states and $H=N-1$ commands. The last state has no new command. For the pendulum and cart-pole, the angle is zero when hanging down and $\pi$ when upright.

LQR and TVLQR subtract the gain times the tracking error. The cart-pole iterative solvers store signed gains. To [execute an accepted plan](+lab/+cartpole/execute_policy.m), use `Ug(k) + Kseq(:,:,k)*(xFbk - Xg(:,k))`, where `xFbk` is the state used for feedback, logged as `Xfbk(:,k)`. The accepted command already includes the feedforward update.

The [racing solver](+lab/+racing/opt_solve.m) stores one sample per row. Use `X(k,:).'` to recover the state as a column vector and `U(k,:).'` for the command. With one row per control update starting at zero seconds, MATLAB row $k$ corresponds to `tick = k - 1` and $t_k=(k-1)T_s$. For a 40 ms control period and a 10 ms physics step, `tick=82` means 3.28 s, row 83 in the control log and row 329 in a log sampled at every physics step. See [notation and log fields](docs/notation.md).

## Lesson 1.12 · Replanning after a push (original experiment 1.8)

```matlab
chapter1_12                     % 20 N for 0.2 s, 10-step window
chapter1_12('on',0)             % same pole, no push
chapter1_12('on',20,50)         % extend the window from 0.5 to 2.5 s
```

Start with panel C. At 6.05 s, compare the second command predicted at 6.00 s with the first command of the new plan. [The MPC loop](+lab/+cartpole/track_mpc.m) starts each solve at the measured state, keeps the target fixed and applies one command. Each solver also gets a baseline that applies feedback every sample using the original gains. The GP is trained once before evaluation.

In `r = chapter1_12('off')`, `r.runs` has one column per solver and one row per policy. Use `r.runs(3,1).predictions{41}.U` to inspect the moving-window iLQR plan at 6.00 s. The [lesson notes](docs/lesson-1.12.md) explain the score and the two horizons.

## Repeat a comparison

Use matched seeds within one experiment. A physical cost can improve while one component gets worse. Compare the same plant, horizon, information and score. The pendulum tracker charges the correction torque, while the cart-pole charges the whole command. The cart-pole evaluator retains failed trials and leaves their group's mean undefined.

```matlab
[summary,trials] = run_experiments(1:100);
cases = lab.examples.partial_sensing();
[summary2,trials2] = run_experiments(1:100,cases);
```

The cart-pole follows the course GP-iLQG experiment. One training history has four rollouts plus separate validation. The calibrated baseline knows the physical process factor. Extension 1 sees exact state transitions and commands through a callback. It learns a command-dependent process covariance with fixed directions. The sensor trials use prescribed measurement noise. The EKF is an execution option.

```matlab
% Eight policies, 20 full-state trials each, plus the separate sensor trials
[summary,trials,history,b] = lab.cartpole.run_experiments();
disp(b.sensors)
% Replay the recorded policy using the true pole length for drawing
lab.cartpole.play_cartpole(b.demo.X,b.demo.U,0.05,lab.cartpole.test_plant(),b.replay)

% A single unknown-noise fit and the full ten-seed comparison
[h,data] = lab.cartpole.run_extension1(748);
[stats,audit,rows] = lab.cartpole.run_noise_experiments();
```

The batch functions keep results in memory by default. To save a replay and export a silent video, use `out = tempname;`, `lab.cartpole.run_experiments(out);` and `lab.cartpole.export_replay(out);`. The optional export needs an MPEG-4 writer. Use `lab.cartpole.run_noise_experiments(tempname,748,12001:12003)` for a short archived calibration run. Choose a fresh folder because fixed output names are reused.

## Verify

From the repository root, run `python tools/check_conventions.py` to check file and entry point names, local links and formula formatting. Then run the MATLAB tests.

```matlab
checks = runtests('tests');
assert(~any([checks.Failed]))
```

The original experiments were tested with MATLAB R2026a and use the included data. Rebuilding the lap geometry and running the full test suite require Image Processing Toolbox. The optional reference check calls `lqr` and `dlqr` from Control System Toolbox and skips when unavailable. The MATLAB tests cover Chapter 1 training and rollouts, Chapter 2 controllers, policies and logs, and Chapter 3 sensing, SLAM, planning and [mission replay](tests/TestRaceMission.m). Fresh INI runs and SAC training use the WSL environment below.

## Local simulation workspace

The optional F1Tenth-INI installation and C++ builds live in a separate `Optimal-Control-Lab-Workspace/` under the projects folder. See the [workspace layout](docs/roadmap.md). Generated MATLAB logs and videos can go in the ignored `results/` folder.
