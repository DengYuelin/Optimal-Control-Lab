# 教材与原实验对照

[课程目录](curriculum.md) · [符号约定](notation.md) · [课程图册 PDF](course-map.pdf) · [赛车复现指南](racing-run.md) · [项目首页](../README.md)

**本表收录前三章 69 节可运行实验。** 前两章共 43 节，[第三章 26 节](#sensing)沿用赛车与仿真记录。[第四章 20 节](curriculum.md#realtime)已定稿，尚无实验入口。按节号复现时使用下表，查旧讲义、图片或日志时请按原 24 个实验号查找。

| 正式教材 | 新入口 | 复用与新增 |
|---|---|---|
| [1.1　限时停车与 LQR](lesson-1.1.md) | [chapter1_01.m](../chapter1_01.m) | 原 1.1 的调节与限时实验，增加只看位置、提高动作代价和双时限比较。 |
| [1.2　跟车与抗恒力](lesson-1.2.md) | [chapter1_02.m](../chapter1_02.m) | 原 1.1 的前馈与积分实验，增加同时跟车和受力的四组对照。 |
| [1.3　读数不等于位置](lesson-1.3.md) | [chapter1_03.m](../chapter1_03.m) | 合并原 1.1 的随机力与带噪反馈、原 1.2 的有限观测，增加 MAP 和 MMSE 的首拍比较。 |
| [1.4　自由摆的能量](lesson-1.4.md) | [chapter1_04.m](../chapter1_04.m) | 沿用原 1.3 的单摆，新增四种积分方法、两个步长和解析解对照。 |
| [1.5　沿起摆轨迹纠偏](lesson-1.5.md) | [chapter1_05.m](../chapter1_05.m) | 沿用原 1.3 的直立平衡与轨迹跟踪，增加起摆过程中的电机限幅。 |
| [1.6　一拍动作的长期影响](lesson-1.6.md) | [chapter1_06.m](../chapter1_06.m) | 复用原 1.4 的问题，增加自动微分、协态反传和逐拍中心差分。 |
| [1.7　自己求起摆动作](lesson-1.7.md) | [chapter1_07.m](../chapter1_07.m) | 复用原 1.4 的 iLQR 与 DDP，比较首次更新、试步时的局部反馈和步长。 |
| [1.8　起摆与接管](lesson-1.8.md) | [chapter1_08.m](../chapter1_08.m) | 复用原 1.5 的能量起摆和 LQR，增加不同初始角速度下的接管时刻与行程对照。 |
| [1.9　杆长辨识](lesson-1.9.md) | [chapter1_09.m](../chapter1_09.m) | 保留原 1.5 的闭环辨识，重放 1.8 的推力，交叉比较杆长与 RK4 子步数。 |
| [1.10　用力越大，波动越大](lesson-1.10.md) | [chapter1_10.m](../chapter1_10.m) | 复用原 1.6 的随机控制，增加校准杆长对照，交叉比较两种控制律和两种反馈信息。 |
| [1.11　未知残差与 GP-iLQG](lesson-1.11.md) | [chapter1_11.m](../chapter1_11.m) | 复用原 1.7 的 GP 和求解器，校准杆长后增加载荷，分开测量均值与方差的贡献。 |
| [1.12　何时改计划？](lesson-1.12.md) | [chapter1_12.m](../chapter1_12.m) | 复用原 1.8 的滚动优化，比较外力、前瞻长度和相邻两拍的计划，回放实际指令。 |
| [1.13　四个桨能控制什么？](lesson-1.13.md) | [chapter1_13.m](../chapter1_13.m) | 从纵向剖面到三维刚体，对比悬停、倾斜与推力补偿。 |
| [1.14　怎样表示姿态误差？](lesson-1.14.md) | [chapter1_14.m](../chapter1_14.m) | 用 13 个状态分量存储、12 维局部误差反馈，核对符号与雅可比。 |
| [1.15　给了路径就能飞吗？](lesson-1.15.md) | [chapter1_15.m](../chapter1_15.m) | 检查两套时刻表，比较三维 TVLQR 与误差状态 iLQR。 |
| [1.16　惩罚和约束](lesson-1.16.md) | [chapter1_16.m](../chapter1_16.m) | 在横向模型中比较限幅、外罚和增广拉格朗日 iLQR。 |
| [1.17　怎样解有约束的问题？](lesson-1.17.md) | [chapter1_17.m](../chapter1_17.m) | 用同一受限模型比较一次 QP 与 SQP，分别诊断无解和迭代未完。 |
| [1.18　只迭代一次行吗？](lesson-1.18.md) | [chapter1_18.m](../chapter1_18.m) | 比较完整 SQP 与拆分准备和反馈阶段的 RTI。 |
| [1.19　只靠仿真选动作](lesson-1.19.md) | [chapter1_19.m](../chapter1_19.m) | 用 MPPI 扰动控制序列，观察候选轨迹，按相同扰动和约束复查。 |
| [1.20　谁来检查动作？](lesson-1.20.md) | [chapter1_20.m](../chapter1_20.m) | 复用 1.1 小车，比较限幅、CBF-QP 和采样制动后备轨迹。 |
| [1.21　允许自己决定进度](lesson-1.21.md) | [chapter1_21.m](../chapter1_21.m) | 恢复三轴平移，比较时刻表与两种 MPCC 进度权重，留下一条越界记录。 |
| [1.22　第二次飞能学到什么？](lesson-1.22.md) | [chapter1_22.m](../chapter1_22.m) | 分开检验 GP、历史终端状态与 LMPC 剩余代价，反转风向后重验。 |
| [1.23　能直接学动作吗？](lesson-1.23.md) | [chapter1_23.m](../chapter1_23.m) | 在 1.1 小车上训练线性高斯 SAC，用折扣 LQR 核对均值反馈与价值。 |

用 `run_lab("1." + string(1:23),"results/chapter1")` 导出第一章全部结果图。只跑新增部分可用 `run_lab("1." + string(13:23))`。[章末练习](chapter1-review.md)使用 1.21 的返回值。旧版 `run_lab(1:8)` 仍按原编号运行，原 `chapter03.m` 是单摆实验。

<a id="additions"></a>

## 第二章 20 节的正式入口

| 教材与讲义 | MATLAB 入口 | 对照实验 |
|---|---|---|
| [2.1　把循迹写成控制问题](lesson-2.1.md) | [chapter2_01.m](../chapter2_01.m) | 给定中线，冻结 PID，按相同里程比较两档速度。 |
| [2.2　逐拍移植到 C++](lesson-2.2.md) | [chapter2_02.m](../chapter2_02.m) | 重放 630 拍，核对指令、投影与控制器记忆，再换车。 |
| [2.3　命令什么时候生效？](lesson-2.3.md) | [chapter2_03.m](../chapter2_03.m) | 分开测试积分步长、接口收发、控制周期和传输延迟。 |
| [2.4　什么时候需要轮胎模型？](lesson-2.4.md) | [chapter2_04.m](../chapter2_04.m) | 同一转向脉冲下核对几何、线性和饱和轮胎的预测。 |
| [2.5　把误差反馈装上车](lesson-2.5.md) | [chapter2_05.m](../chapter2_05.m) | 固定增益、加前馈、按车速和里程更新增益。 |
| [2.6　定位只能给估计值](lesson-2.6.md) | [chapter2_06.m](../chapter2_06.m) | 同为 2 cm 的抖动与偏置，分别怎样影响指令？ |
| [2.7　刹车和转向一起算](lesson-2.7.md) | [chapter2_07.m](../chapter2_07.m) | 联合优化转向与制动，部署 iLQR 和 iLQG。 |
| [2.8　预测满足边界吗？](lesson-2.8.md) | [chapter2_08.m](../chapter2_08.m) | 从软惩罚到显式边界，区分违规、无解与碰墙。 |
| [2.9　求解器怎么部署？](lesson-2.9.md) | [chapter2_09.m](../chapter2_09.m) | 对照手写与自动微分，生成 C 代码，测 SQP 和 RTI。 |
| [2.10　把采样放进同一预算](lesson-2.10.md) | [chapter2_10.m](../chapter2_10.m) | 把 MPPI 与导数法放在同一模型与计算期限下。 |
| [2.11　解没来或不可用](lesson-2.11.md) | [chapter2_11.m](../chapter2_11.m) | 按故障类型拒发、保持、制动，检查恢复。 |
| [2.12　按时也可能有危险](lesson-2.12.md) | [chapter2_12.m](../chapter2_12.m) | 用 CBF-QP 检查制动余量、延迟和接管。 |
| [2.13　参考还是可行的吗？](lesson-2.13.md) | [chapter2_13.m](../chapter2_13.m) | 从地图得到基准，只换路面、模型或速度计划。 |
| [2.14　偏离赛线一定是错吗？](lesson-2.14.md) | [chapter2_14.m](../chapter2_14.m) | 给 MPCC 走线自由，比较已知与隐藏附着。 |
| [2.15　同一份 GP 放在哪里？](lesson-2.15.md) | [chapter2_15.m](../chapter2_15.m) | 固定 GP，比较离线与滚动求解，另测小型残差网络。 |
| [2.16　成功圈能否和 GP 互补？](lesson-2.16.md) | [chapter2_16.m](../chapter2_16.m) | 检查历史能否沿用，再组合 GP 与 LMPC。 |
| [2.17　训练策略并移植](lesson-2.17.md) | [chapter2_17.m](../chapter2_17.m) | 三种训练条件，逐拍核对 JAX 和 C++，再跑整圈。 |
| [2.18　策略与 MPC 如何分工？](lesson-2.18.md) | [chapter2_18.m](../chapter2_18.m) | 策略给速度与直接给动作，分别开关安全过滤。 |
| [2.19　第一次和练习后谁能跑完？](lesson-2.19.md) | [chapter2_19.m](../chapter2_19.m) | 对照首次与等量练习后的完赛、有效圈时和侧滑。 |
| [2.20　还有哪些场景会失败？](lesson-2.20.md) | [chapter2_20.m](../chapter2_20.m) | 主动找反例，冻结回归场景，另用独立抽样估计失败率。 |

`run_lab("2." + string(1:20),"results/chapter2")` 导出 20 张结果图。[章末检验](chapter2-review.md)使用 2.20 的碰撞记录。旧讲义中的原赛车实验改用 `experiment2_XX` 调用，原有 C++ 文件夹和结果路径保持不变。

> 例如原 1.8 是 MPC，对应新 1.12。原 2.8 是超时处理，对应新 2.11。新 2.8 讨论边界约束，可先运行原 2.7。

<a id="sensing"></a>

## 第三章 3.1–3.26 的正式入口

这 26 节按教材节号运行，沿用第二章的数据和模型，没有对应的原实验编号。

| 教材与讲义 | MATLAB 入口 | 沿用的数据与新增对照 |
|---|---|---|
| [3.1　控制器当时知道什么？](lesson-3.1.md) | [chapter3_01.m](../chapter3_01.m) | 从 2.20 的碰墙记录分离估计、请求和送达，比较去偏置与去延迟。 |
| [3.2　传感器装在车上哪里？](lesson-3.2.md) | [chapter3_02.m](../chapter3_02.m) | 复现事故前 40 帧激光扫描，分别改变安装角和位姿时间戳。 |
| [3.3　什么量可以直接测？](lesson-3.3.md) | [chapter3_03.m](../chapter3_03.m) | 用 2.3 的舵机模型重放 2.4 的四组转向，比较航向重建方法。 |
| [3.4　只靠自己能推多远？](lesson-3.4.md) | [chapter3_04.m](../chapter3_04.m) | 从起点到 17.40 s 碰墙，比较轮式里程计与惯性推算的漂移。 |
| [3.5　几种读数不一致时信谁？](lesson-3.5.md) | [chapter3_05.m](../chapter3_05.m) | 用 3.4 的轮速、陀螺和模拟位姿观测，比较只估位姿与同时估计零偏和比例误差。 |
| [3.6　现在才收到上一拍的观测](lesson-3.6.md) | [chapter3_06.m](../chapter3_06.m) | 给 3.5 的位姿包加入乱序和跳变，比较到达即用、回退重算和创新门控。 |
| [3.7　同一辆车装了多枚 IMU，可以直接取平均吗？（讨论）](lesson-3.7.md) | [chapter3_07.m](../chapter3_07.m) | 在同一段直道和入弯运动上模拟两枚 IMU，检查安装、对时、共同噪声和断路。 |
| [3.8　激光扫到的墙能校正漂移吗？](lesson-3.8.md) | [chapter3_08.m](../chapter3_08.m) | 对照帧间和地图 ICP，遮住远处回波，检查直道上哪个方向最容易失去约束。 |
| [3.9　不知道车在哪个弯怎么办？](lesson-3.9.md) | [chapter3_09.m](../chapter3_09.m) | 比较局部 ICP、全图粒子滤波与失配后重定位，再把估计送回 2.6 的 C++ 控制器。 |
| [3.10　眼前哪些地方能走？](lesson-3.10.md) | [chapter3_10.m](../chapter3_10.m) | 重放碰墙前的扫描，把最远光束与留足车身宽度的通道作对照。 |
| [3.11　看不到弯后，第一拍怎么选？](lesson-3.11.md) | [chapter3_11.m](../chapter3_11.m) | 五次 C++ 无图驾驶，分别改变选弧评分和视距限速，再逐拍核对 MATLAB 输出。 |
| [3.12　边开边拼图为什么有两道墙？](lesson-3.12.md) | [chapter3_12.m](../chapter3_12.m) | 用同一组首圈扫描比较里程计叠图与局部子图匹配，再撤掉人为陀螺零偏。 |
| [3.13　这里是起点，还是另一个相似的弯？](lesson-3.13.md) | [chapter3_13.m](../chapter3_13.m) | 验证回环并重建地图，比较无回环、正确回环、误回环及鲁棒损失。 |
| [3.14　地图修正后，车为什么突然打方向？](lesson-3.14.md) | [chapter3_14.m](../chapter3_14.m) | 固定交接时刻，比较保留连续坐标系、只修正位姿和同步变换短参考。 |
| [3.15　地图闭合就能提速吗？](lesson-3.15.md) | [chapter3_15.m](../chapter3_15.m) | 从回环修正后的栅格提取闭合基线，和原图比较接缝、左右宽度与外扩车身净空。 |
| [3.16　走得短就跑得快吗？](lesson-3.16.md) | [chapter3_16.m](../chapter3_16.m) | 中线、短线和低曲率线都按 1.6 m/s 跟踪，比较三次 C++ 闭环的用时、误差与饱和。 |
| [3.17　下一弯要求减速，应该从哪里刹车？](lesson-3.17.md) | [chapter3_17.m](../chapter3_17.m) | 在同一条赛线上对照逐点限速、双向传播和漏掉接缝，再降低附着系数。 |
| [3.18　计划交给控制器时还缺什么？](lesson-3.18.md) | [chapter3_18.m](../chapter3_18.m) | 保持车辆输入相同，检查非均匀采样、跨圈查表与失效的参考包。 |
| [3.19　原赛线被挡，地图上还有路吗？](lesson-3.19.md) | [chapter3_19.m](../chapter3_19.m) | 在自建图中用激光发现路障，比较二维 A* 的折线、三种平滑结果和封路停车。 |
| [3.20　地图上有路，赛车转得过去吗？](lesson-3.20.md) | [chapter3_20.m](../chapter3_20.m) | 在同一发卡弯比较 A* 与 Hybrid A*，用同一控制器跑三档速度并检查能否接回赛线。 |
| [3.21　多出来的一团点，真是前车吗？](lesson-3.21.md) | [chapter3_21.m](../chapter3_21.m) | 比较单帧残差与多帧跟踪，检查墙角误报、静止目标和漏检。 |
| [3.22　等我开到弯心，前车会在哪里？](lesson-3.22.md) | [chapter3_22.m](../chapter3_22.m) | 在直道、弯道与遮挡下，比较两种预测的误差和整车覆盖率。 |
| [3.23　前车突然减速，什么时候要收油？](lesson-3.23.md) | [chapter3_23.m](../chapter3_23.m) | 给两种跟车策略同一段急刹，检查时距、排队指令与制动余量。 |
| [3.24　什么时候能超，什么时候该放弃？](lesson-3.24.md) | [chapter3_24.m](../chapter3_24.m) | 比较只跟车、一次决定和逐拍复查，记录退出超车的时刻和实际净空。 |
| [3.25　跑慢了，问题出在哪一层？](lesson-3.25.md) | [chapter3_25.m](../chapter3_25.m) | 空场逐项替换定位、地图与限速，再对齐前车横移时的观测、预测、决策与执行。 |
| [3.26　从陌生赛道出发，能否自主竞速？](lesson-3.26.md) | [chapter3_26.m](../chapter3_26.m) | 从静止起步建图，不重置车辆，用同一地图跑空场、静态路障、慢车与漏帧恢复。 |

`run_lab("3." + string(1:26),"results/chapter3")` 导出 26 张结果图。需要重新运行时，分别查看[事故观测采集](racing-run.md#sensing)、[3.9 闭环复现](racing-run.md#localization)、[3.11 无图首圈采集](racing-run.md#explore)、[赛线和绕行闭环](racing-run.md#planning)、[动态遇车实验](racing-run.md#traffic)及[整车验收](racing-run.md#mission)。

## 双积分器、单摆和倒立摆 · 8 个原实验

| 原实验与资料 | MATLAB 入口 | 正式教材 | 原实验内容与教材补充 |
|---|---|---|---|
| <a id="e1-1"></a>1.1　双积分器的六种反馈实验 | [chapter01.m](../chapter01.m) | [1.1](curriculum.md#s1-1)、[1.2](curriculum.md#s1-2)、[1.3](curriculum.md#s1-3) | 线性反馈、限时、前馈、积分和带噪反馈。 |
| <a id="e1-2"></a>1.2　有限观测与编码器零偏 | [chapter02.m](../chapter02.m) | [1.3](curriculum.md#s1-3) | 差分、卡尔曼估速与不可观测性。新 1.3 已补充估计准则对照。 |
| <a id="e1-3"></a>1.3　单摆起摆与 TVLQR | [chapter03.m](../chapter03.m) | [1.4](curriculum.md#s1-4)、[1.5](curriculum.md#s1-5) | 已补充自由摆的能量与相位对照、限力矩起摆和同步回放。 |
| <a id="e1-4"></a>1.4　单摆轨迹优化 | [chapter04.m](../chapter04.m) | [1.6](curriculum.md#s1-6)、[1.7](curriculum.md#s1-7) | 已补充协态梯度与自动微分核验、试步反馈和更新过程对照。 |
| <a id="e1-5"></a>1.5　Cart-pole 杆长辨识 | [chapter05.m](../chapter05.m) | [1.8](curriculum.md#s1-8)、[1.9](curriculum.md#s1-9) | 已补充高速接管、行程与积分精度对照。 |
| <a id="e1-6"></a>1.6　随机动力学与 iLQG | [chapter06.m](../chapter06.m) | [1.10](curriculum.md#s1-10) | 增加杆长校准和两种控制律的 EKF 对照。 |
| <a id="e1-7"></a>1.7　GP-iLQG | [chapter07.m](../chapter07.m) | [1.11](curriculum.md#s1-11) | 保留多轮学习，新增固定 GP 的均值与方差对照。 |
| <a id="e1-8"></a>[1.8　滚动优化与受扰恢复](lesson-1.12.md) | [chapter08.m](../chapter08.m) | [1.12](curriculum.md#s1-12) | 同一个模型，比较一次规划、固定终点重算和滑动窗口。 |

原 1.5 的[参考轨迹生成器](../+lab/+cartpole/generate_ref_traj.m)默认沿用只看角度的接管条件。[新 1.8](lesson-1.8.md)增加角速度门限，原参考仍供 1.9–1.12 使用。

## F1Tenth-INI 赛车 · 16 个原实验

| 原实验与资料 | MATLAB 入口 | 正式教材 | 原实验内容与教材补充 |
|---|---|---|---|
| <a id="e2-1"></a>[2.1　运动学模型与 PID](experiment-2.1.md) | [experiment2_01.m](../experiment2_01.m) | [2.1](curriculum.md#s2-1)、[2.2](curriculum.md#s2-2) | 中线循迹、两档速度、C++ 逐拍移植和 INI 闭环。 |
| <a id="e2-2"></a>[2.2　舵机、采样与延迟](experiment-2.2.md) | [experiment2_02.m](../experiment2_02.m) | [2.3](curriculum.md#s2-3) | 对齐请求、下发与实际轮角。FMI 作为新增背景。 |
| <a id="e2-3"></a>[2.3　动力学自行车模型](experiment-2.3.md) | [experiment2_03.m](../experiment2_03.m) | [2.4](curriculum.md#s2-4) | 用转向脉冲比较轮胎力模型，保留原 PID。 |
| <a id="e2-4"></a>[2.4　路径误差与反馈增益](experiment-2.4.md) | [experiment2_04.m](../experiment2_04.m) | [2.5](curriculum.md#s2-5) | 前馈、固定 LQR、TVLQR 与纵向 PI。 |
| <a id="e2-5"></a>[2.5　带噪状态反馈](experiment-2.5.md) | [experiment2_05.m](../experiment2_05.m) | [2.6](curriculum.md#s2-6) | 分别改变随机抖动与持续偏差。 |
| <a id="e2-6"></a>[2.6　非线性联合跟踪](experiment-2.6.md) | [experiment2_06.m](../experiment2_06.m) | [2.7](curriculum.md#s2-7) | 离线优化，再按估计里程插值，用反馈修正目标转角与纵向加速度。 |
| <a id="e2-7"></a>[2.7　线性与非线性 MPC](experiment-2.7.md) | [experiment2_07.m](../experiment2_07.m) | [2.8](curriculum.md#s2-8) | 已限制输入，对越界加罚。显式路径约束与不可行初态为新增。 |
| <a id="e2-8"></a>[2.8　热启动与超时处理](experiment-2.8.md) | [experiment2_08.m](../experiment2_08.m) | [2.11](curriculum.md#s2-11) | 原实验人为判定一次迟到，检查拒发和异常输入回退。新 2.11 另测未收敛与无解。 |
| <a id="e2-9"></a>[2.9　地图到赛线和速度](experiment-2.9.md) | [experiment2_09.m](../experiment2_09.m) | [2.13](curriculum.md#s2-13) | 提供基准参考。规划细节可作第三章的预备材料。 |
| <a id="e2-10"></a>[2.10　附着与速度重规划](experiment-2.10.md) | [experiment2_10.m](../experiment2_10.m) | [2.13](curriculum.md#s2-13) | 比较只改预测附着与同时重算参考速度。 |
| <a id="e2-11"></a>[2.11　简化 MPCC](experiment-2.11.md) | [experiment2_11.m](../experiment2_11.m) | [2.14](curriculum.md#s2-14) | 允许自主选线，观察进度与偏差之间的权衡。 |
| <a id="e2-12"></a>[2.12　GP-iLQG 与 GP-MPC](experiment-2.12.md) | [experiment2_12.m](../experiment2_12.m) | [2.15](curriculum.md#s2-15) | 固定参考，比较 GP 修正、滚动求解与边界余量。 |
| <a id="e2-13"></a>[2.13　GP-MPC 与 LMPC](experiment-2.13.md) | [experiment2_13.m](../experiment2_13.m) | [2.16](curriculum.md#s2-16) | 加入成功圈的终端评价。当前为软惩罚。 |
| <a id="e2-14"></a>[2.14　GP 与终端学习的组合](experiment-2.14.md) | [experiment2_14.m](../experiment2_14.m) | [2.16](curriculum.md#s2-16) | 按两个独立开关比较四组竞速结果。 |
| <a id="e2-15"></a>[2.15　SAC 训练与 C++ 推理](experiment-2.15.md) | [experiment2_15.m](../experiment2_15.m) | [2.17](curriculum.md#s2-17) | 已随机化初态和两档附着。新增延迟和舵机参数对照。 |
| <a id="e2-16"></a>[2.16　陌生路面的九种方法](experiment-2.16.md) | [experiment2_16.m](../experiment2_16.m) | [2.19](curriculum.md#s2-19) | 固定预算、练习前后与侧滑复盘。场景反例搜索见新 2.20。 |
