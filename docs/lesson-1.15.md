# 1.15　给了路径就能飞吗？

[课程目录](curriculum.md#s1-15) · [符号约定](notation.md) · [上一节　怎样表示姿态误差？](lesson-1.14.md) · [MATLAB 入口](../chapter1_15.m) · [下一节　惩罚和约束](lesson-1.16.md)

**同一条通道，要求 8 s 飞完和 4 s 飞完，能否只改控制器增益？** 先不加反馈，算出按时到达每个点需要的四个桨推力。若连无扰动的请求都越界，先改时刻表。再对可执行的版本施加相同的初态偏差，比较两种反馈方案。

```matlab
[r,fig] = chapter1_15();
disp(r.demands)                     % 按时通过所需的物理量
disp(r.summary)                     % 8 s 任务上的实际推演
disp(r.history)                     % 从 TVLQR 出发改进的每一轮
lab.quad.replay(r)                  % 实际三维飞行，虚线为带时间的目标
```

![同一路径两种节奏对应的倾角和各桨推力范围。慢速条件下，对同一个初态偏差比较 TVLQR 与误差状态 iLQR。](lesson-1.15-results.png)

## 一条曲线，两张时刻表

[空间曲线](../+lab/+flight/path.m)已给定，$s\in[0,1]$ 表示无量纲进度，距离单位为 m。

$$
\mathbf{p}_{\mathrm{path}}(s)=[6s,\ 1.15\sin(2\pi s),\ 1+s+0.35\sin(\pi s)]^\top.
$$

沿曲线先横移再反向转弯，起终点高度分别为 1 m 和 2 m。通道半径为 0.35 m。偏航固定为零，机头保持朝世界 $x$ 正向的水平投影，侧移时允许机身倾斜。几何路径只决定经过什么地方，穿越节奏由另一条函数给出。

令 $\tau=t/T$ 表示归一化时间，$T$ 是飞行总时长。选用九次多项式

$$
s(t)=126\tau^5-420\tau^6+540\tau^7-315\tau^8+70\tau^9.
$$

起点和终点的一至四阶导数都为零，便于平滑连接悬停。用 $\mathbf{p}_s,\mathbf{p}_{ss}$ 表示曲线对进度的一、二阶导数。按链式法则，

$$
\mathbf{v}=\mathbf{p}_s\dot s,\qquad \mathbf{a}=\mathbf{p}_{ss}\dot s^2+\mathbf{p}_s\ddot s.
$$

将 $T$ 减半，同一进度处的速度变成两倍，加速度变成四倍。图 B、C 用进度作横轴，两个时刻表各取 200 个区间。8 s 组的采样间隔为 40 ms，4 s 组为 20 ms，采样点在曲线上一一对应。快速组只计算需求，后面真正执行的控制器周期为 40 ms。

## 从所需加速度倒推出单桨推力

给定位置和偏航的时间函数，可以用它们的导数恢复状态和输入。这是四旋翼在此理想模型下的微分平坦性用法。[参考生成器](../+lab/+quad/reference.m)按以下顺序计算。

1. 由 [1.13](lesson-1.13.md) 的平移方程求世界系推力 $\mathbf{f}_{\mathrm{W}}=m(\mathbf{a}+g\mathbf{e}_3)$，总推力 $F=\lVert\mathbf{f}_{\mathrm{W}}\rVert$，机体向上轴 $\mathbf{b}_3=\mathbf{f}_{\mathrm{W}}/F$。
2. 令 $\mathbf{b}_1$ 沿 $\mathbf{e}_2\times\mathbf{b}_3$ 并单位化，$\mathbf{e}_2=[0,1,0]^\top$，$\mathbf{b}_2=\mathbf{b}_3\times\mathbf{b}_1$。这样 $R_{\mathrm{WB}}=[\mathbf{b}_1,\mathbf{b}_2,\mathbf{b}_3]$ 给出了偏航为零的姿态。这里要求向上分力为正，以排除零推力与方向退化。
3. 对三个单位轴求导。$R_{\mathrm{WB}}^\top\dot R_{\mathrm{WB}}$ 是角速度的叉乘矩阵，$R_{\mathrm{WB}}^\top\ddot R_{\mathrm{WB}}$ 的反对称部分给出角加速度的叉乘矩阵。因为 $\mathbf{b}_3$ 依赖 $\mathbf{a}$，这一步用到位置的三、四阶导数。
4. 由 $\boldsymbol{\tau}=J_{\mathrm{B}}\dot{\boldsymbol{\omega}}+\boldsymbol{\omega}\times(J_{\mathrm{B}}\boldsymbol{\omega})$ 求力矩，解分配矩阵得到四桨推力 $\mathbf{u}$。对照 35° 倾角上限和每桨 0–4.5 N 的范围。

| 用时 | 峰值加速度（m/s²） | 峰值倾角 | 单桨最小至最大（N） | 采样点检查 |
|---|---:|---:|---:|---|
| 8 s | 3.548 | 20.34° | 2.335 至 2.638 | 通过 |
| 4 s | 14.193 | 58.29° | −0.703 至 6.293 | 超限 |

图 C 的色带给出每个进度点四桨中的最小值和最大值。**4 s 组同时出现推力过大与要求反向推力的问题。** 直接把命令裁到允许范围会改变合力和力矩，原时刻表的可实现性随之丢失。慢速组也只是通过了离散采样点的检查，尚未检验电机动态或采样间的连续约束。

## 把连续参考变成可推演的名义轨迹

连续逆动力学在每拍开头给出的推力，保持 40 ms 后通常无法精确落在下一个参考状态。和 [1.9](lesson-1.9.md) 类似，先让离散模型实际走一遍。[跟踪实验](../+lab/+quad/tracking.m)保留了三组不同的数据。

| 变量 | 含义 |
|---|---|
| `r.ref` | 8 s 的定时目标，从几何路径和时刻表直接生成 |
| `r.runs(1)` | 从原始悬停点出发，沿目标先做一次 TVLQR 反馈推演，得到满足离散动力学的名义状态与动作 |
| `r.runs(2:3)` | 从同一个偏移初态起飞，分别执行 TVLQR 和 iLQR 的结果 |

名义轨迹与连续目标最大相距约 1.27 mm。接下来沿这条名义轨迹再次线性化，调用 [1.5 的 Riccati 递推](../+lab/+control/finite_lqr.m)获得时变反馈。两组都把初始位置偏移设为 $[0.10,-0.16,0.05]^\top$ m，在参考机体系额外施加 $[0.08,-0.05,0.52]^\top$ rad 的旋转向量，初速和角速度保持为零。

## 换初态之后，沿用反馈还是重新优化？

分清两个参照。`r.ref.X` 是连续目标离散采样值，用来报告位置偏差。`r.runs(1)` 是可推演的离散轨迹，下面固定为评分参考 $(\mathbf{x}_{\mathrm{ref},k},\mathbf{u}_{\mathrm{ref},k})$。用 [1.14 的局部误差](lesson-1.14.md) 定义 $\mathbf{e}_k=\mathbf{x}_k\boxminus\mathbf{x}_{\mathrm{ref},k}$，$\Delta\mathbf{u}_k=\mathbf{u}_k-\mathbf{u}_{\mathrm{ref},k}$。$H=200$ 个控制区间对应 $N=201$ 个状态，TVLQR 的控制律和两组共同的评分为

$$
\mathbf{u}_k=\mathbf{u}_{\mathrm{ref},k}-K_k\mathbf{e}_k,\qquad
J=\tfrac12\mathbf{e}_N^\top Q_f\mathbf{e}_N+
\tfrac12\sum_{k=1}^{H}(\mathbf{e}_k^\top Q\mathbf{e}_k+\Delta\mathbf{u}_k^\top R\Delta\mathbf{u}_k).
$$

权重按位置、局部姿态、速度、角速度排列，$Q=\operatorname{diag}(50,50,60,10,10,6,5,5,6,0.2,0.2,0.3)$，$R=0.5 I_4$，$Q_f=20Q$。只对推力修正收费，按此定义名义轨迹代价为零。

[误差状态 iLQR](../+lab/+quad/improve.m) 从 TVLQR 实际飞出的轨迹出发。每轮线性化中心 $(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)$ 会移动，评分参考保持固定。令 $G_k$ 表示目标误差对当前局部增量的雅可比，$\bar{\mathbf{e}}_k=\bar{\mathbf{x}}_k\boxminus\mathbf{x}_{\mathrm{ref},k}$。代码用 $G_k^\top Q\bar{\mathbf{e}}_k$ 和 $G_k^\top QG_k$ 构造一阶项和近似曲率，按 [1.7](lesson-1.7.md) 缩小前馈步长，在完整非线性推演上检查代价。这里至多优化五轮，启动后没有逐拍重算。

**检查增益符号。** TVLQR 的 `r.K` 配外部负号。iLQR 的试探动作写作 $\mathbf{u}^{\mathrm{new}}_k=\bar{\mathbf{u}}_k+\alpha\mathbf{k}_k+K_k\delta\mathbf{x}_k$，其中 $\delta\mathbf{x}_k=\mathbf{x}^{\mathrm{new}}_k\boxminus\bar{\mathbf{x}}_k$。`r.Kilqr` 保存最后一次反推得到的带符号增益。[`rollout`](../+lab/+quad/rollout.m) 与 TVLQR 共用负号接口，因此传入 `r.L = -r.Kilqr`，前馈方向只乘步长 $\alpha$。

| 方法 | 代价 J | 到定时目标的位置 RMS（m） | 最大距离（m） | 单桨范围（N） |
|---|---:|---:|---:|---:|
| TVLQR | 31.967 | 0.04718 | 0.19554 | 1.257 至 4.200 |
| 误差状态 iLQR | 31.118 | 0.04744 | 0.19520 | 1.085 至 4.090 |

第一轮更新就把代价降到约 31.130，后面收益很小。位置 RMS 反而略升，因为总分还考虑姿态、速度和推力修正。两组到定时点的距离都小于 0.35 m，因此在检查时刻对曲线的最短距离也小于半径。反过来，落后于时刻表并不必然意味着飞出通道。

```matlab
disp(max(abs(r.fast.acc-4*r.ref.acc),[],'all'))
disp(r.summary.peakPosition < r.model.radius)
lab.quad.replay(r,struct('time',4.0))    % 通道中点附近
```

本例的推力和通道余量都在执行后核算。若一次推演已越界，怎样让求解器主动改动作？[下一节](lesson-1.16.md)把约束放进优化过程。
