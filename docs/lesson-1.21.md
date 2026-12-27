# 1.21　允许自己决定进度

[课程目录](curriculum.md#s1-21) · [符号约定](notation.md) · [上一节　谁来检查动作？](lesson-1.20.md) · [MATLAB 入口](../chapter1_21.m) · [下一节　第二次飞能学到什么？](lesson-1.22.md)

**2 秒时必须飞到半程，还是可以自己决定何时过弯？** [1.15](lesson-1.15.md) 给定空间曲线和时刻表。本节保留曲线、半径 0.35 m 的通道和两端悬停要求。把进度放进优化变量，让飞行器自己决定在通道内怎样分配时间。这里的模型预测轮廓控制（MPCC）改变了目标，求解器仍可沿用滚动优化。

```matlab
[r,fig] = chapter1_21();
disp(r.summary)
lab.flight.replay(r,[4 6])        % 同一风场，在 3D 图里对照
```

![三维曲线的水平投影、实测进度、同一地点的速度和各风场下最大偏差。](lesson-1.21-results.png)

## 先分开三种进度

[给定曲线](../+lab/+flight/path.m)为 $\mathbf{p}_{\mathrm{path}}(s)=[6s,1.15\sin(2\pi s),1+s+0.35\sin(\pi s)]^\top$，$s\in[0,1]$。它从 $(0,0,1)$ 到 $(6,0,2)$ m，$s$ 只表示曲线参数，沿线走相同的 $\Delta s$ 未必走过相同距离。

| 进度 | 从哪里来 | 用在什么地方 |
|---|---|---|
| 指定进度 $s_{\mathrm{ref}}(t)$ | 4 s 的五次平滑时刻表，结束后保持 1 | 固定时刻表组的跟踪代价 |
| 虚拟进度 $\sigma_{k+i\mid k}$ | 求解器选择窗口末端进度及其变化率，三次插值得到中间各拍 | 计算预测误差和前进奖励 |
| 实测进度 $s_k$ | 将真实位置[投影](../+lab/+flight/project.m)到曲线，先粗搜，再用牛顿法局部细化 | 每次重算的起点和执行评分 |

若只奖励 $\sigma$，优化器可能把虚拟目标移到很远，飞行器却留在原地。令 $\mathbf{e}=\mathbf{p}-\mathbf{p}_{\mathrm{path}}(\sigma)$，以单位切向量 $\mathbf{t}=\mathbf{p}'_{\mathrm{path}}(\sigma)/\lVert\mathbf{p}'_{\mathrm{path}}(\sigma)\rVert$ 分解出有符号切向误差 $e_{\mathrm{lag}}=\mathbf{t}^\top\mathbf{e}$ 和横向轮廓误差 $\mathbf{e}_{\mathrm{c}}=\mathbf{e}-\mathbf{t}e_{\mathrm{lag}}$。前者为负表示飞行器落后于虚拟目标。实际越界检查另算位置到整条曲线的最短距离。

## 这次控制器能发什么命令？

[外环模型](../+lab/+flight/fly_step.m) 取 $\mathbf{x}_k=[\mathbf{p}_k^\top,\mathbf{v}_k^\top]^\top$，只保留世界系位置、速度。假设内环已补偿重力，外环发送加速度指令 $\mathbf{u}_k$，限制 $\lVert\mathbf{u}_k\rVert\le4.5$ m/s²。沿用 1.16–1.19 的阻力形式和采样周期 $h=0.1$ s。阻力与风使实际净加速度 $\mathbf{a}_k$ 有别于指令。下式中绝对值和乘法 $\odot$ 按分量计算。

$$
\mathbf{a}_k=\mathbf{u}_k-0.25\mathbf{v}_k\odot\lvert\mathbf{v}_k\rvert+\mathbf{w}(p_{x,k}),\qquad
\mathbf{p}_{k+1}=\mathbf{p}_k+h\mathbf{v}_k+\tfrac12 h^2\mathbf{a}_k,\qquad \mathbf{v}_{k+1}=\mathbf{v}_k+h\mathbf{a}_k.
$$

[局部风场](../+lab/+flight/disturbance.m)按世界系横坐标变化，在中段提供逆风和侧风。表中风场倍率 $\lambda_{\mathrm{wind}}$ 乘在 $[-1.4,0.9\cos(\pi p_x/3),0]^\top\sin^2(\pi p_x/6)$ 上，单位为 m/s²。范围外取零。控制器看得到完整状态，预测时取 $\mathbf{w}=\mathbf{0}$。本节的 4 s 五次时刻表用于给外环施加时间压力。1.15 使用了更高阶的时刻表和四桨动力学，两组的可行性不能互推。

## 怎样在一拍内比较许多种飞法？

[求解器](../+lab/+flight/plan.m)每次向前看 $H=10$ 拍，使用同一批候选同时比较位置、速度与控制代价。下面用 $k$ 表示当前实测拍号，候选有 $n$ 个动作。第 $i=1,\ldots,n$ 个动作 $\mathbf{u}_{k+i-1\mid k}$ 把状态推到 $\mathbf{x}_{k+i\mid k}$。`plan.m` 的 `predicted(:,:,i)` 存这一步结束时的位置。

1. 在进度增量 0.005–0.46、终端进度率 0–0.48 s⁻¹ 的网格上选一对值。末端位置在曲线上，速度沿切线。接近终点时也允许用 2–10 拍抵达终点并悬停。
2. 给定窗口起终位置和速度，双积分器最小化净加速度平方和，得到随时间仿射变化的加速度。令 $T=nh$，$\Delta\mathbf{p}=\mathbf{p}_{\mathrm{f}}-\mathbf{p}_k-T(\mathbf{v}_k+\mathbf{v}_{\mathrm{f}})/2$，下标 $\mathrm{f}$ 指候选终点。第 $i$ 个区间为

$$
\mathbf{a}_{k+i-1\mid k}=\frac{\mathbf{v}_{\mathrm{f}}-\mathbf{v}_k}{T}+
\left(\frac{n+1}{2}-i\right)\frac{12\Delta\mathbf{p}}{h^2n(n^2-1)}.
$$

3. 补偿预测阻力，逐拍检查指令上限、虚拟进度不倒退以及 $\lVert\mathbf{p}_{k+i\mid k}-\mathbf{p}_{\mathrm{path}}(\sigma_{k+i\mid k})\rVert\le0.35$ m。这个距离约束比最近点判定更保守。只在合格方案中比较代价。若有限候选集为空，记录 `emptySets`，对违反量加罚后选一个方案，并限制发出的首拍指令。
4. 只发第一拍，收到新状态后再选。这是一族有限的候选轨迹，不能用「没找到」证明原问题无解。

每个阶段用**本拍动作和下一拍位置**计分。记 $j=k+i-1$，按预测进度分解位置误差。三组的共同代价为

$$
\ell_{j\mid k}=h\left(1+8\lVert\mathbf{e}_{\mathrm{c},j+1\mid k}\rVert^2+
18e_{\mathrm{lag},j+1\mid k}^2+0.018\lVert\mathbf{u}_{j\mid k}\rVert^2\right).
$$

固定时刻表组再加 $60h\lVert\mathbf{p}_{j+1\mid k}-\mathbf{p}_{\mathrm{path}}(s_{\mathrm{ref}}(t_{j+1}))\rVert^2$，提早到达时补齐时间项。MPCC 去掉这个时刻要求，用进度权重 $\gamma_{\mathrm{prog}}$ 奖励前进。

$$
J=\sum_{j=k}^{k+n-1}\ell_{j\mid k}-\gamma_{\mathrm{prog}}(\sigma_{k+n\mid k}-s_k).
$$

## 先读时间，再核对通道

图 B 中，风场倍率 1.7、飞了 1 s 时，固定组进度为 0.117，MPCC 6 已到 0.181。到 4 s 时，分别为 0.962 和 0.955。早段领先不意味着每一段都更快。图 C 按实测进度对齐，就能看出 MPCC 在第二个弯后较早降速。

| 风场倍率 | 固定 4 s 时刻表 | MPCC，$\gamma_{\mathrm{prog}}=3$ | MPCC，$\gamma_{\mathrm{prog}}=6$ |
|---:|---:|---:|---:|
| 0 | 4.0 s / 0.310 m | 4.2 s / 0.158 m | 3.9 s / 0.280 m |
| 1.7 | 4.6 s / 0.308 m | 4.8 s / 0.322 m | 4.5 s / 0.303 m |
| 2.0 | 越界 / 0.361 m | 越界 / 0.391 m | 越界 / 0.398 m |

每格为到达时间和最大偏差。起点静止，离终点小于 0.025 m 且速度小于 0.05 m/s 才算到达。`valid` 还要求每拍位置和指令都合规。这里只检查采样点，没有检查采样间隔内的整段轨迹。

无风时，加大进度奖励能更快到达，同时耗费更多控制量，$\sum_{k=1}^{N-1} h\lVert\mathbf{u}_k\rVert^2$ 从 33.61 升到 37.30。强风下三组都越界，尤其固定时刻表组每拍都找到合格预测。**给控制器调速自由，并没有补上漏建的风。**

```matlab
d = r.audit;
k = d.breach;
disp([d.time(k),d.predictedDistance(k),d.actualDistance(k)])
disp(d.accelerationResidual(:,k))
disp(d.horizons)
lab.flight.replay(r,[7 9],struct('time',2.1))
```

这份记录留给[章末排查练习](chapter1-review.md)。[下一节](lesson-1.22.md)先在较弱的风场完成一次飞行，再试着利用这条记录减少预测误差或改变窗口末端的决策。
