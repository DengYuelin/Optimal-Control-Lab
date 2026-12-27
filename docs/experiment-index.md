# 教材与原实验对照

[课程目录](curriculum.md) · [课程图册 PDF](course-map.pdf) · [赛车复现指南](racing-run.md) · [项目首页](../README.md)

**教材按 43 节组织，1.1–1.12 已按新节号拆分。** 从新讲义开始时使用下表的入口。复现旧讲义、图片或日志时，往下查原 24 个实验号。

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

用 `run_lab("1." + string(1:12))` 顺序执行前十二节。只跑小车倒立摆可用 `run_lab("1." + string(8:12))`。旧版 `run_lab(1:8)` 仍按原编号运行，原 `chapter03.m` 是单摆实验。

> 例如原 1.8 是 MPC，对应新 1.12。原 2.8 是超时处理，对应新 2.11。新 2.8 讨论边界约束，可先运行原 2.7。

## 双积分器、单摆和倒立摆 · 8 个原实验

| 原实验与资料 | MATLAB 入口 | 正式教材 | 已有内容和差距 |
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

| 原实验与资料 | MATLAB 入口 | 正式教材 | 已有内容和差距 |
|---|---|---|---|
| <a id="e2-1"></a>[2.1　运动学模型与 PID](lesson-2.1.md) | [chapter2_01.m](../chapter2_01.m) | [2.1](curriculum.md#s2-1)、[2.2](curriculum.md#s2-2) | 中线循迹、两档速度、C++ 逐拍移植和 INI 闭环。 |
| <a id="e2-2"></a>[2.2　舵机、采样与延迟](lesson-2.2.md) | [chapter2_02.m](../chapter2_02.m) | [2.3](curriculum.md#s2-3) | 对齐请求、下发与实际轮角。FMI 作为新增背景。 |
| <a id="e2-3"></a>[2.3　动力学自行车模型](lesson-2.3.md) | [chapter2_03.m](../chapter2_03.m) | [2.4](curriculum.md#s2-4) | 用转向脉冲比较轮胎力模型，保留原 PID。 |
| <a id="e2-4"></a>[2.4　路径误差与反馈增益](lesson-2.4.md) | [chapter2_04.m](../chapter2_04.m) | [2.5](curriculum.md#s2-5) | 前馈、固定 LQR、TVLQR 与纵向 PI。 |
| <a id="e2-5"></a>[2.5　带噪状态反馈](lesson-2.5.md) | [chapter2_05.m](../chapter2_05.m) | [2.6](curriculum.md#s2-6) | 分别改变随机抖动与持续偏差。 |
| <a id="e2-6"></a>[2.6　非线性联合跟踪](lesson-2.6.md) | [chapter2_06.m](../chapter2_06.m) | [2.7](curriculum.md#s2-7) | 离线规划，再按里程执行转向与速度反馈。 |
| <a id="e2-7"></a>[2.7　线性与非线性 MPC](lesson-2.7.md) | [chapter2_07.m](../chapter2_07.m) | [2.8](curriculum.md#s2-8) | 已限制输入，对越界加罚。显式路径约束与不可行初态为新增。 |
| <a id="e2-8"></a>[2.8　热启动与超时处理](lesson-2.8.md) | [chapter2_08.m](../chapter2_08.m) | [2.11](curriculum.md#s2-11) | 已有迟到、拒发和异常输入对照。未收敛与无解需另测。 |
| <a id="e2-9"></a>[2.9　地图到赛线和速度](lesson-2.9.md) | [chapter2_09.m](../chapter2_09.m) | [2.13](curriculum.md#s2-13) | 提供基准参考。规划细节可作第三章的预备材料。 |
| <a id="e2-10"></a>[2.10　附着与速度重规划](lesson-2.10.md) | [chapter2_10.m](../chapter2_10.m) | [2.13](curriculum.md#s2-13) | 比较只改预测附着与同时重算参考速度。 |
| <a id="e2-11"></a>[2.11　简化 MPCC](lesson-2.11.md) | [chapter2_11.m](../chapter2_11.m) | [2.14](curriculum.md#s2-14) | 允许自主选线，观察进度与偏差之间的权衡。 |
| <a id="e2-12"></a>[2.12　GP-iLQG 与 GP-MPC](lesson-2.12.md) | [chapter2_12.m](../chapter2_12.m) | [2.15](curriculum.md#s2-15) | 固定参考，比较 GP 修正、滚动求解与边界余量。 |
| <a id="e2-13"></a>[2.13　GP-MPC 与 LMPC](lesson-2.13.md) | [chapter2_13.m](../chapter2_13.m) | [2.16](curriculum.md#s2-16) | 加入成功圈的终端评价。当前为软惩罚。 |
| <a id="e2-14"></a>[2.14　GP 与终端学习的组合](lesson-2.14.md) | [chapter2_14.m](../chapter2_14.m) | [2.16](curriculum.md#s2-16) | 按两个独立开关比较四组竞速结果。 |
| <a id="e2-15"></a>[2.15　SAC 训练与 C++ 推理](lesson-2.15.md) | [chapter2_15.m](../chapter2_15.m) | [2.17](curriculum.md#s2-17) | 已随机化初态和两档附着。新增延迟和舵机参数对照。 |
| <a id="e2-16"></a>[2.16　陌生路面的九种方法](lesson-2.16.md) | [chapter2_16.m](../chapter2_16.m) | [2.19](curriculum.md#s2-19) | 固定预算、练习前后与侧滑复盘。场景反例搜索见新 2.20。 |

<a id="additions"></a>

## 哪些新节暂时没有独立的对应实验？

这些节次尚无同题的原实验。可以借用下列材料理解前置知识，不要根据教材节号猜测脚本名。

| 教材范围 | 本次纳入的主题 | 可先查看 |
|---|---|---|
| [1.13–1.15](curriculum.md#s1-13) | 三维姿态、四桨推力、参考可行性与局部误差 | [单摆 TVLQR](../chapter03.m) 和 [iLQR](../chapter04.m) 的递推思路 |
| [1.16–1.20](curriculum.md#s1-16) | 显式约束、SQP、RTI、MPPI、CBF-QP | [滚动优化](../chapter08.m)与[现有求解器的限制](solver-notes.md) |
| [1.21–1.23](curriculum.md#s1-21) | 三维通道进度、跨轮学习与小车策略 | [赛车 MPCC](lesson-2.11.md)、[历史终端项](lesson-2.13.md)与[SAC](lesson-2.15.md) |
| [2.9–2.10](curriculum.md#s2-9) | 生成求解器、实时迭代和同预算采样对比 | [现有非线性 MPC](lesson-2.7.md) |
| [2.12](curriculum.md#s2-12) | 命令安全过滤与回退 | [已有的迟到与非法输入处理](lesson-2.8.md) |
| [2.18](curriculum.md#s2-18) | 策略给速度、MPC 执行与残差策略 | [直接输出动作的 SAC](sac-notes.md) |
| [2.20](curriculum.md#s2-20) | 反例搜索、回归集和独立失效率估计 | [陌生路面评分](lesson-2.16.md) |

[回到课程目录](curriculum.md) · [查看完整运行步骤](racing-run.md)
