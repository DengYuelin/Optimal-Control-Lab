# 符号与代码对照

[课程目录](curriculum.md) · [实验编号](experiment-index.md) · [MATLAB 入口](../run_lab.m) · [赛车日志](racing-run.md)

先挑一拍，找出控制器看见的状态、拿它和谁比较、发了什么命令。读图、看代码和推公式时，三件事要能一一对上。

## 1　从第一个状态数起

以 $h=0.05$ s 的单摆为例。第 1 个状态在零时刻，第 1 条力矩作用到 0.05 s。模拟 3 s 要执行 60 条指令，保留 61 个状态。一般地，

$$
t_k=(k-1)h,\qquad N=H+1,\qquad
\mathbf{x}_{k+1}=F(\mathbf{x}_k,\mathbf{u}_k),\qquad k=1,\ldots,H.
$$

连续模型写作 $\dot{\mathbf{x}}=f(\mathbf{x},\mathbf{u})$，离散的一步映射写作 $F$。例如 [1.4](lesson-1.4.md) 对相同的 $f$ 选不同积分方法，就会得到不同的 $F$。[1.9–1.11](lesson-1.9.md) 需要区分杆长、积分子步或真实与名义模型，用带下标的 $\Phi$ 指明具体的一步积分结果。

| 量 | 第一章 MATLAB | 第二章求解器轨迹 | C++、Python 或日志 |
|---|---|---|---|
| 第 $k$ 个状态 | `X(:,k)` | `X(k,:)` 存一行，数学上仍是列向量 | 数组索引 `k-1` |
| 第 $k$ 条指令 | `U(:,k)` | `U(k,:)` | 零基控制计数 `tick=k-1` |
| 终端状态 | `X(:,N)` | `X(N,:)` | 索引 `H`，无新指令 |
| 按时间索引的第 $k$ 个增益 | `Kseq(:,:,k)` | `opt_solve` 的 `K(:,:,k)` | 增益表索引 `k-1` |

$H$ 是区间数，$N$ 是状态数。阶段代价求和到 $H$，若有独立的终端代价，只在 $N$ 收一次。第一章批量采样时，一列也可以表示一个独立样本，具体看函数签名。[赛车求解器](../+lab/+racing/opt_solve.m)用行存样本，读回列向量时用 `X(k,:).'`。小车倒立摆保留了一个历史例外。[`design_policy`](../+lab/+cartpole/design_policy.m) 接收按列排的 `p.Xref`，进入 [`iLQR`](../+lab/+cartpole/iLQR.m) 时转为 `XOUT = p.Xref.'`，每行一个状态。返回的 `plan.X` 和 `plan.U` 仍按列排。特别是 $N=4$ 时，参考矩阵是 $4\times4$，光看形状无法辨别方向。

**预测窗口可以从 0 开始。** 在第 $k$ 拍，$\mathbf{x}_{k+i\mid k}$ 表示当前计划中向前 $i$ 步的预测。$i=0$ 是本拍起点，$i=H$ 是窗口末端。省略绝对时刻时写 $\mathbf{x}_{i\mid k}$，局部数组第 1 项仍对应偏移 0。赛车推导中也简写为 $\mathbf{x}_i$，用 $F$ 或 $F_0$ 表示一个控制周期的车辆映射。见 [1.12](lesson-1.12.md) 和 [2.8](lesson-2.8.md)。

**先区分赛车的控制和物理时钟。** 控制周期 $T_s$ 对应 `p.Ts`，物理步长 $h$ 对应 `p.dt`。在 40 ms 控制、10 ms 积分的基准里，`tick=82` 是 $t=3.28$ s，控制记录的第 $k=83$ 行。在从零时刻逐物理步记一行的文件里，同一时刻是第 $j=329$ 行。先确认文件的采样频率，再用时间戳核对。`a.sample(k)` 可以直接找到 [2.3](lesson-2.3.md) 的物理行。`rollout` 的 `X`、`U` 和 `actual` 按物理步记，`a.U(a.sample(k),:)` 才是第 $k$ 拍请求。额外的收发周期和队列延迟改变读到的观测与生效的时间。

## 2　参考、名义轨迹和估计各有用途

列向量用粗体小写，整段状态和指令用 $\mathbf{X},\mathbf{U}$。标量输入写 $u_k$，多通道输入写 $\mathbf{u}_k$。矩阵按作用命名，例如 $A_k,B_k,K_k$。转置写 $A^\top$。

| 问题 | 数学记号 | 代码里常见的名字 |
|---|---|---|
| 仿真车实际在哪里 | $\mathbf{x}_k$ | `X`、`truth`、真值列 |
| 能交给控制器的是什么 | $\hat{\mathbf{x}}_k$ | `xhat`、`estimate`、估计列 |
| 任务要求到哪里 | $\mathbf{x}_{\mathrm{ref},k},\mathbf{u}_{\mathrm{ref},k}$ | `Xref`、`Uref` |
| 优化器正围绕哪条轨迹展开 | $\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k$ | `plan.X`、`plan.U` 或已接受的 `Xg`、`Ug` |
| 离任务目标多远 | $\mathbf{e}_k=\mathbf{x}_k-\mathbf{x}_{\mathrm{ref},k}$ | 评分时用真值，反馈时按可用信息换成估计 |
| 偏离当前优化轨迹多少 | $\delta\mathbf{x}_k=\mathbf{x}_k-\bar{\mathbf{x}}_k$ | `dx`，角度和姿态用局部差 |

单摆从下垂静止起摆。如果当前试算轨迹也从这里出发，相对试算轨迹的角度偏差为 0，相对直立目标的角度误差却有 $\pi$ rad。若把两个误差调换，第一拍就会不同。

## 3　判断增益是否已经带负号

| 设计与使用阶段 | 如何得到动作 | 对应实现 |
|---|---|---|
| LQR、TVLQR 跟踪 | $\mathbf{u}_{\mathrm{ref},k}-K_k\mathbf{e}_k$ | [Riccati 递推](../+lab/+control/finite_lqr.m)、[赛车三状态反馈](../+lab/+racing/track_step.m) |
| iLQR、DDP、iLQG 试探一条新轨迹 | $\bar{\mathbf{u}}_k+\alpha\mathbf{k}_k+K_k\delta\mathbf{x}_k$ | [前向试探](../+lab/+control/trajectory_step.m)、[赛车局部求解](../+lab/+racing/opt_solve.m) |
| 执行已经接受的策略 | $\bar{\mathbf{u}}_k+K_k(\hat{\mathbf{x}}_k-\bar{\mathbf{x}}_k)$ | [小车倒立摆](../+lab/+cartpole/execute_policy.m)、[C++ 局部策略](../racing/advanced/solver.hpp) |

在后两行，负号已经进入反馈增益。这个约定只说明负号放在哪里，增益矩阵的元素本身可以有正有负。$\mathbf{k}_k$ 是前馈增量，标量时写 $k_k$，代码里常见 `kseq` 或 `d`。小车倒立摆的 `plan.k` 存整串前馈增量，`plan.K` 存反馈增益。步长 $\alpha$ 只缩放前馈增量。计划已接受后不再叠加它。[1.15](lesson-1.15.md) 的飞行回放保留用减号的 `r.L`，按上表加号使用时取 `r.Kilqr = -r.L`。

**快速自检。** 偏差为 $+0.1$，反馈增益大小为 2。若在动作处相减，改变量是 $-2(0.1)$。若表里存 $-2$，动作处相加也得到 $-0.2$。先核对这一拍，再看闭环轨迹。

## 4　不要把同形状的矩阵互换

| 记号 | 含义 | 容易混淆之处 |
|---|---|---|
| $F_k=[A_k\ B_k]$ | 离散映射 $F$ 在第 $k$ 个名义点的雅可比 | $A_k$ 对状态求导，$B_k$ 对输入求导。力的符号如 $F_{\max}$ 有单位 N |
| $Q,R,Q_f$ | 状态、输入、终端误差的代价权重 | 由设计者指定，允许随时间变化。旋转矩阵要标明坐标系 |
| $\mathbf{p}_k,P_k$ | 局部价值函数的一阶项与 Hessian | $P_k$ 决定偏差如何影响剩余代价 |
| $\mathbf{q},\mathcal{Q}$ | 局部状态与动作展开的一阶项和二阶项 | $\mathcal{Q}_{uu}$ 也计入动作对后续状态的影响，代码常写 `Qk` |
| $H_{\mathrm{obs}},K_e$ | 观测矩阵、估计器增益 | $K_e$ 乘创新量，控制增益 $K$ 乘状态误差 |
| $W,V,\Pi$ | 过程噪声协方差、观测噪声协方差、估计误差协方差 | [2.6](lesson-2.6.md) 的 $\Sigma$ 统计闭环状态波动。标准差带原单位，方差带平方单位 |

[1.3](lesson-1.3.md) 的 `filter.H` 是观测矩阵，[1.17](lesson-1.17.md) 的 `q.H` 是二次规划的 Hessian。高斯过程的核矩阵、强化学习的动作价值函数、四旋翼的惯量在各自推导中单独定义。读到一个字母时，先检查它对应哪一组输入、输出和单位。

## 5　跨模型时先确认状态顺序

| 系统 | 状态顺序 | 输入与方向 |
|---|---|---|
| 双积分小车 | $[p,v]^\top$ | 力 $u$，N，正向沿轨道 |
| 单摆 | $[\theta,\omega]^\top$ | 力矩 $u$，N·m，$\theta=0$ 向下，$\pi$ 向上 |
| 小车倒立摆 | $[p,\theta,v,\omega]^\top$ | 水平力 $u$，N，$v=\dot p$、$\omega=\dot\theta$ |
| 三维四旋翼 | $[\mathbf{p}^\top,\mathbf{q}^\top,\mathbf{v}^\top,\boldsymbol{\omega}^\top]^\top$ | 四桨推力，N。四元数标量在前，机体系到世界系。13 维存储，12 维局部误差 |
| 通道横向模型（1.16–1.19） | $[y,v]^\top$，这里 $v=\dot y$ | 横向加速度指令 $u$，m/s²，沿世界系 $y$ 轴为正 |
| 飞行外环（1.21–1.22） | $[\mathbf{p}^\top,\mathbf{v}^\top]^\top$ | 三轴加速度指令，m/s²，内环按假设执行 |
| 赛车运动学推演 | $[x_R,y_R,\psi,v_x]^\top$ | $R$ 表示后轴中点。向前为正，向左转为正 |
| 赛车联合优化 | $[s,e_y,e_\psi,v_x,\delta]^\top$ | $[\delta_{\mathrm{cmd}},a_{\mathrm{cmd}}]^\top$，rad 和 m/s²。$\delta$ 为当前轮角 |

2.5 的三状态反馈按 $[e_y,e_\psi,\delta-\delta_{\mathrm{ref}}]^\top$ 排列，2.6 再考虑估计误差。2.7 预先求出一系列增益，执行时按估计里程插值，不再按时钟直接查表。

赛车的 $s$ 沿规定方向增加。局部弯道沿给定中线，整圈实验沿地图提取的基线，起点和长度各自定义。在两种坐标系中，后轴位于中线或基线左边时 $e_y$ 为正，$e_\psi$ 为车头航向减道路切向角，折回 $[-\pi,\pi)$。横向 PID 输入取 $-e_y$，纵向 PI 输入取 $v_{x,\mathrm{ref}}-v_x$。$L$ 是轴距，整圈长度单独标为 $L_{\mathrm{lap}}$。横摆角速度 $r=\dot\psi$ 和航向误差变化率 $\dot e_\psi=r-\kappa\dot s$ 只有在道路切向不转动时才相同。

## 6　沿着一条命令查日志

保留历史 CSV、模型权重和绑定接口的列名。下表针对 [2.7 以后的记录](racing-run.md)，读取时按列名选取，不能假定不同表格的列号相同。

| 环节 | 常见字段 | 怎么读 |
|---|---|---|
| 评分真值 | `s,ey,epsi,v,wheel` | 里程 m、横向偏差 m、航向误差 rad、纵向速度 m/s、实际轮角 rad |
| 交给控制器的估计 | `sh,yh,ph,vh,dh` | 同样顺序，`ph` 是估计航向误差 |
| 请求 | `steer,acc` | 转角目标与有符号加速度 |
| 接受、保持或替换 | `sent,brake` | `brake` 是有符号的加速度，正值表示加速 |
| 队列出口 | `appliedSteer,appliedAcc` | 在单独记录队列出口的监督实验里，车真正收到这组目标。验收记录用 `sent,brake` 表示队列出口 |
| 执行 | `wheel` | 当前实际轮角，可能还没到达本拍目标 |

[2.2 的移植记录](lesson-2.2.md)另用 `delta_rad` 表示请求。INI 轨迹中的 `actual_rad` 表示实际轮角。日志时间 `t`、`t_s` 用 s，计算时间 `us` 用 μs，周期与延迟字段后缀 `Ms` 用 ms。角度在模型内使用 rad，图上换算为度时标 °。终止行没有新控制动作，勿将填充值计入命令统计。

### 第三章的两只时钟

[3.1](lesson-3.1.md) 沿用第二章的控制拍 $k$，周期 $T_s=0.04$ s。[3.2 和 3.4 的补采记录](racing-run.md#sensing)以物理步 $j$ 为基准，步长 $h=0.01$ s。两张表都从第 1 行、零时刻开始。控制拍 $k$ 对应物理步 $j=4(k-1)+1$。例如 17.20 s 是控制表第 431 行、物理步表第 1721 行。3.2 的激光表每帧有 108 行，按时间戳匹配。3.11 和 3.26 的 `ranges.csv` 每行一帧，分别按秒和物理步数标记。

| 记号 | 代码与单位 | 读表时注意 |
|---|---|---|
| $\delta_{\mathrm{applied},j},\hat\delta_j$ | `deltaApplied`、`deltaHat`，rad | 前者是已送达的目标，对应验收表 `sent`。后者是区间起点的轮角估计，本步指令更新的是 $\hat\delta_{j+1}$。 |
| $\omega_{\mathrm{rear},j},n_j$ | `omegaRear`（rad/s）、`counts`（累计计数） | 轮速与横摆角速度的单位相同，旋转轴不同。第 $j$ 段的计数差 $n_{j+1}-n_j$ 到段末才可用。 |
| $\tilde r_j,\tilde{\mathbf a}_{I,j}$ | `gyroZ`（rad/s）、`ax,ay`（m/s²） | 波浪号表示读数。加速度对应 IMU 安装点，沿车体前、左方向分解。 |
| $x_R,y_R,\psi$ | `xR,yR,psi`，m、m、rad | 激光标定用世界系后轴位姿。[航位推算](lesson-3.4.md)把起步后轴位姿设为零，累计转角保留整圈。 |

### 融合、匹配和重定位

| 讲义 | 记号与字段 | 容易混淆的地方 |
|---|---|---|
| [3.5](lesson-3.5.md) | $[x_R,y_R,\psi,s_v,b_g,s_g]^\top$ | 位置与航向相对起步后轴。$s_v,s_g$ 是无量纲比例误差，$b_g$ 是陀螺零偏（rad/s）。$s$ 单独出现仍指赛道里程。 |
| [3.6](lesson-3.6.md) | `stamp`、`arrival`、`nis` | 前两项是采样和到达的物理步行号，换成秒需先减一再乘 $h$。$\boldsymbol\nu^\top S^{-1}\boldsymbol\nu$ 是归一化创新平方，$S$ 为创新协方差。 |
| [3.7](lesson-3.7.md) | $V$、$\mathbf w$、$b_A,b_B$ | 此处 $V$ 是两路陀螺噪声协方差，非对角元表示共同噪声。$\mathbf w$ 为合成权重，$b_A,b_B$ 为各自零偏。 |
| [3.8](lesson-3.8.md) | `scan.angle`、`scan.range`、`info.rms` | `angle` 以 rad 表示，`range` 每行对应一帧。`info.rms` 只统计参与局部 ICP 的点到线残差，单位 m。 |
| [3.9](lesson-3.9.md) | $J$、$w_i$、`poseCm`、`trueCm` | $J$ 是截断墙距的均方（m²），$w_i$ 是粒子归一化权重。闭环 `poseCm` 按控制时刻评估质心位置，`trueCm` 按里程评估真实后轴横向偏差，两者单位均为 cm。 |

[2.6 的控制器](lesson-2.6.md#observation-protocol)在地图坐标系接收质心位置。已知地图系后轴位姿时，传入 $\hat{\mathbf p}_C=\hat{\mathbf p}_R+l_r[\cos\hat\psi,\sin\hat\psi]^\top$。若估计在起步坐标系，还要先确定起点在地图中的位置与方向。

### 无图驾驶、建图与坐标变换

| 讲义 | 记号与字段 | 读图和对齐方式 |
|---|---|---|
| [3.10](lesson-3.10.md) | $\rho,\alpha,d_L,L_{\mathrm{occ}}$ | 量程和方位从雷达原点量起，车身检查以后轴为原点，$d_L=0.39137$ m。$L_{\mathrm{occ}}$ 为栅格占用的对数几率，$L$ 仍为轴距。 |
| [3.11](lesson-3.11.md) | `wanted`、`steer`、`sight`、`cap`、`margin` | 候选转角与平滑后的目标均为 rad。$S$ 是选中弧的估计视距（m），限速用 m/s，停车余量 $m_{\mathrm{stop}}$ 用 m。`station` 是评分用基线里程。这里 `v` 是后轮角速度换算的 $\tilde v_x$，第二章评分表的 `v` 是真值。 |
| [3.12](lesson-3.12.md) | `odom`、`prediction`、`pose`、`key` | 分别为独立积分、当前帧匹配前的初值、匹配后的局部位姿和关键帧的扫描行号。第 $k$ 帧对应物理行 $j=4(k-1)+1$。 |
| [3.13](lesson-3.13.md) | $\mathbf{q}_i,\mathbf{z}_{ij}$、`travelM`、`priorM` | 图节点总数记为 $N_{\mathrm g}$，节点位姿与相对位姿观测用 m、m、rad。`travelM` 沿估计轨迹累加，`priorM` 量到发车原点的直线距离，二者均不读取评分里程。 |
| [3.14](lesson-3.14.md) | $O,M$、`before`、`after`、`inputCm`、`peakCm` | 同一时刻的连续系和地图系后轴位姿。首拍反馈量与全段横向偏离峰值均以 cm 显示，后者统一回到连续系评分。 |

### 赛线、参考包与绕行

| 讲义 | 记号与字段 | 约定 |
|---|---|---|
| [3.15](lesson-3.15.md) | `geom`、`grid.free`、`margin` | 每行是基线点 $x,y$ 和左右宽度，单位 m。只走已确认空闲格。`margin` 是车身前后左右的单侧外扩量。本节净空上限 0.60 m。 |
| [3.16](lesson-3.16.md) | $d_i,\mathbf{n}_i,\kappa_i$ | 位移 $d_i$ 沿基线左法向，正值向左。曲率按偏移后各段的方向差与实际距离计算，单位 m⁻¹。 |
| [3.17](lesson-3.17.md) | $\Delta s_i,v_{x,i},\eta$ | 第 $i$ 段连接第 $i$ 点和后继点，闭合时最后一段返回首点。$\eta$ 为横向附着预算比例，驱动和制动上限均用正数表示。 |
| [3.18](lesson-3.18.md) | `rows`、`mapId`、`version`、`issued`、`until` | 11 列表已把偏移写进位置，闭合查表补首点。地图和计划版本分别核对，发车计时用 s，接收时刻须落在左闭右开的有效期。 |
| [3.19](lesson-3.19.md) | $g,h$、`searchMs`、`minM` | 搜索中的 $g,h$ 是累计代价与启发值。搜索耗时用 ms，最小分离量来自外扩矩形对禁入格的检查，正值是净空下界。 |
| [3.20](lesson-3.20.md) | `sat`、`slewSteps`、`endCm`、`endDeg` | 依次按 40 ms 指令、10 ms 轮角变化、末帧后轴与目标的距离和航向差统计。`geometry.gapM` 检查外扩车身，`summary.gapM` 按实际车身评分，均截到 0.50 m。 |
| [3.21](lesson-3.21.md) | `track.x`、`P`、`age`、`valid` | 地图系车身中心 $[x_C,y_C,\dot x_C,\dot y_C]^\top$、协方差 $\Pi_k$、距最近关联的秒数 $\tau_{\mathrm{age}}$、是否有效。这里速度分量沿地图轴。控制器自车状态中的 $v_x$ 仍沿车身纵轴。 |
| [3.22](lesson-3.22.md) | `pred.pose`、`yaw`、`sigmaS`、`sigmaD`、`halfS`、`halfD` | `pose` 为预测车身中心位姿，`yaw` 为道路切向角。后四项为道路切向、左法向的位置标准差与计入车身投影及两倍标准差的半占用，单位 m。 |
| [3.23](lesson-3.23.md) | $\hat g$、$v_{\mathrm{close}}$、$D_q$、$v_q$、$h_{\mathrm{safe}}$ | `ticks.gap` 为估计净距，`closing` 正值表示接近。`queuedM`、`queuedV` 为排队期间行程和队尾速度。`reserve` 是制动余量，`forcedBrake` 表示强制制动，PI 自然达到下限不计入。 |
| [3.24](lesson-3.24.md) | `passGap`、`exitGap`、`mergeOKS`、`gapM`、`wallM` | 前两项依次为继续超车和退回后方的预测余量，`mergeOKS` 为滚动组批准回线的时刻。`gapM` 和 `wallM` 为实际矩形对另一辆车和墙的最小分离量，只有墙距截到 0.50 m。$\xi$ 计自超车起点的进度，`peakM` 为控制拍上 $\lvert d-d_{\mathrm{ref}}\rvert$ 的峰值。 |
| [3.25](lesson-3.25.md) | `biasM`、`warpM`、`cap`、`delay` | 依次为向左的定位偏差、地图形变峰值、速度上限和队列拍数。`seenCm` 与 `rmsCm` 分别按观测和实际位置计算横向误差。`lapS` 只记有效圈。 |
| [3.26](lesson-3.26.md) | `step`、`gate`、`fitM`、`locCm`、`gapM` | `step` 是已经过的 10 ms 区间数，`gate` 存物理行号。`fitM` 为激光匹配残差，`locCm` 为评分侧后轴位置误差 RMS。`gapM` 只对有临时目标的区间定义。`road.L` 对应 $L_{\mathrm{lap}}$，`road.p.L` 为轴距 $L$。`ticks.returnAt` 为计划回线进度 $\xi_b$，单位 m，`ticks.merge` 标记回线已获准。3.24 的 `ticks.d` 由真实后轴计算，3.26 的 `ticks.d` 来自估计后轴，评分另按真实位置投影。 |

## 7　文件和编号

- `chapter1_12.m` 是教材 1.12 的入口，对应 `docs/lesson-1.12.md` 与 `docs/lesson-1.12-results.png`。用字符串 `run_lab("2.10")` 指定教材节号，数值 `2.10` 会丢掉末尾的零。
- `chapter01.m` 至 `chapter08.m` 和 `experiment2_01.m` 至 `experiment2_16.m` 用于复现[原实验](experiment-index.md)。赛车结果中的 `r.lesson` 是章内节序号，`r.pair.lesson` 是用于显示的字符串，例如 `"2.10"`。直接沿用原实验结果时，另存 `r.experiment` 供绘图选取数据。原实验 2.9 与 2.10 都属于教材 2.13，绘图按实验号选数据、按教材号标标题。
- 新 MATLAB 包函数沿用小写下划线文件名，主函数与文件名完全一致。MATLAB 帮助首行用大写函数名，混合大小写的接口如 `iLQR`、`GP_iLQG`、`getCost` 保留原拼写。文中算法名称写作 LQR、TVLQR、iLQR、DDP、iLQG、GP-iLQG、GP-MPC、LMPC、MPCC、SAC。
- 新日志把计算时钟、指令阶段和单位写清楚。沿用历史字段时，先查本页和具体讲义中的列定义。

在仓库根目录运行 `python tools/check_conventions.py` 可检查入口、节号、公式格式和链接。MATLAB 中运行 `runtests('tests/TestNotation.m')` 可检查增益正负号、时间对应和重绘所用的实验编号。
