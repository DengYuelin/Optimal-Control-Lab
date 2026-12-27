# 1.18　只迭代一次行吗？

[课程目录](curriculum.md#s1-18) · [符号约定](notation.md) · [上一节　怎样解有约束的问题？](lesson-1.17.md) · [MATLAB 入口](../chapter1_18.m) · [下一节　只靠仿真选动作](lesson-1.19.md)

**1.17 从零指令开始，一次 QP 后越界约 12 cm。飞行中每拍也只解一次 QP，会发生什么？** 上一拍已经算过接下来的一段轨迹，很多工作也能在收到新测量之前完成。

```matlab
[r,fig] = chapter1_18();
disp(r.summary)
disp(unique(r.sqp.status))
disp(unique(r.rti.status))
```

![同一阵风下，开环轨迹越界。完整 SQP 和实时迭代的位置误差几乎重叠，指令差和以毫米计的违反量能揭示差异。](lesson-1.18-results.png)

## 留出修正余量，再让风吹过来

沿用 [1.16 的模型与通道](lesson-1.16.md)，把飞行时间延长到 4.6 s，给抗风留出动作余量。[实验设置](../+lab/+constrained/gust.m)先在无风模型上求一次完整 SQP。离线解供三组共同使用。之后在 $1.2\le t<1.5$ s 施加 −2 m/s² 的横向加速度，共三拍。外力只作用于执行端，控制器能精确读取状态。

- **开环**按离线计划原样发出 46 个指令。
- **完整 SQP**每 100 ms 读取状态，在剩余轨迹上取最多 15 拍的窗口，反复求解至收敛或最多 12 轮。
- **实时迭代（RTI）**用相同窗口，提前准备局部问题，收到测量后只解一次 QP。

两种滚动方案都只发首个动作。下拍复用窗口重叠部分，尾端用原计划补齐。窗口未到达任务终点时，末端权重取 $5Q$。到达终点时用原来的 $Q_f$。最终评分始终用 1.16 的整段代价，外力不计入指令能耗。

## 拆开一轮 SQP

打开 [`rolling.m`](../+lab/+constrained/rolling.m)，在注释 `The measurement first becomes available here` 前后分别看一次。

**准备阶段。** 上一拍发出指令后，用无风模型预测当前状态 $\bar{\mathbf{x}}_{k\mid k-1}$，保留移位后的输入。在[预测轨迹上准备](../+lab/+constrained/prepare.m)好 1.17 的灵敏度矩阵 $S,T$、QP 系数，以及新初态影响线性项和边界的系数。此处 $k$ 为任务拍号，窗口的第一列是第 $k$ 拍，下一列才是第 $k+1$ 拍。

**反馈阶段。** 收到实测 $\mathbf{x}_k$ 后计算 $\delta\mathbf{x}_k=\mathbf{x}_k-\bar{\mathbf{x}}_{k\mid k-1}$。代回 $\Delta\mathbf{X}=S\Delta\mathbf{U}+T\delta\mathbf{x}_k$，只需要修改

$$
\mathbf{f}\leftarrow\mathbf{f}+S^\top\bar Q T\delta\mathbf{x}_k,\qquad
\mathbf{b}\leftarrow\mathbf{b}+
\begin{bmatrix}-T_y\\ T_y\\ 0\\ 0\end{bmatrix}\delta\mathbf{x}_k.
$$

这里 $T_y$ 只取位置行。输入界不随初态改变。[反馈求解器](../+lab/+constrained/feedback.m)继续用已准备的 $H_{\mathrm{QP}},C$ 解一个 QP，再发出首拍指令。完整 SQP 则直接在最新测量处重新展开，允许多次修正预测偏差。

第 13 拍（1.2 s）发出的指令还不知道风已吹来。第 14 拍（1.3 s）才看到位置偏离 −0.01 m、速度偏离 −0.20 m/s，对应侧风加速度 $w=-2$ m/s² 引起的 $\tfrac12 h^2w$ 和 $hw$。

```matlab
a = r.rti.snapshot;
disp([a.predicted,a.x0,a.x0-a.predicted])
disp([r.sqp.U(a.k),r.rti.U(a.k)])   % 约 −0.8215 和 −0.8633 m/s²
```

## 位置曲线重合，就能当作等价吗？

| 指标 | 完整 SQP | RTI |
|---|---:|---:|
| 每拍平均 QP 次数 | 3.37 | 1.00 |
| 执行代价 J | 124.39 | 124.44 |
| 所有预测窗口中最大的非线性回放越界量 | 接近 0 | 0.466 mm |
| 实际执行最大越界量 | 0 | 0.045 mm |

开环最大越界约 0.634 m。图 A 中两种反馈的位置曲线很接近，但图 D 放大后能看到，RTI 的回放仍超过了 1.16 设定的数值容差。预测窗口内的越界不一定实际发生，后面几拍还有机会更新。已经执行的那一步无法撤销。

`prepMs` 和 `feedbackMs` 为本机各拍耗时中位数，`maxFeedbackMs` 是最慢一次反馈。从窗口截取开始计准备时间，从放入测量到选出指令计反馈时间，不计离线规划、诊断回放、下拍初值移位和仿真推进。结果随 MATLAB 预热和系统负载变化。这里没有并行调度任务，也没有让慢指令自动延迟生效。判断能否实时部署，还需检查整拍负载与最坏延迟。

[1.12](lesson-1.12.md)讨论每次重算多远，1.17 讨论怎样近似，RTI 决定每拍何时算、算几轮。[下一节](lesson-1.19.md)固定同样的执行循环，尝试用一批候选轨迹代替求导。
