# 1.17　怎样解有约束的问题？

[课程目录](curriculum.md#s1-17) · [符号约定](notation.md) · [上一节　惩罚和约束](lesson-1.16.md) · [MATLAB 入口](../chapter1_17.m) · [下一节　只迭代一次行吗？](lesson-1.18.md)

**二次规划求出来的轨迹完全在通道里。把同一串输入送进仿真，为什么还是越界了 12 cm？** 把预测的轨迹与实际推演分开保存，才能定位误差来自哪一步。

```matlab
[r,fig] = chapter1_17();
disp(r.summary)
disp(r.sqp.history)
disp([r.once.stop,r.sqp.stop,r.unreachable.stop])
```

![第一轮线性模型满足边界，装回阻力后轨迹越界。反复求解局部问题后，SQP 和增广拉格朗日 iLQR 的指令几乎重叠。右下图是一个单独的无解初态。](lesson-1.17-results.png)

## 先把线性跟踪写成一个 QP

沿用 [1.16](lesson-1.16.md) 的 3.8 s 时刻表、38 个动作、代价函数和约束。先拿掉阻力，此时离散动力学恰好是 1.1 的双积分器。令 $H=38$，$N=H+1$。单拍状态增量 $\delta\mathbf{x}_k=\mathbf{x}_k-\bar{\mathbf{x}}_k$，动作增量 $\delta u_k=u_k-\bar u_k$。沿名义轨迹线性化，由

$$
\delta\mathbf{x}_{k+1}=A_k\delta\mathbf{x}_k+B_k\delta u_k,\qquad k=1,\ldots,H
$$

向前代入得到 $\Delta\mathbf{X}=S\Delta\mathbf{U}+T\delta\mathbf{x}_1$。这里把未来状态增量 $\delta\mathbf{x}_2,\ldots,\delta\mathbf{x}_N$ 依次堆成 76 维列向量 $\Delta\mathbf{X}$，把 $\delta u_1,\ldots,\delta u_H$ 堆成 38 维列向量 $\Delta\mathbf{U}$。初始状态已知，单独列出。打开 [`prepare.m`](../+lab/+constrained/prepare.m)，`S` 和 `T` 的第 $2k-1,2k$ 行对应第 $k+1$ 个状态。

先取 $\delta\mathbf{x}_1=\mathbf{0}$。令 $\mathbf{E}$ 依次堆叠 $\bar{\mathbf{x}}_k-\mathbf{x}_{\mathrm{ref},k}$，$k=2,\ldots,N$。$\bar Q$ 是对应的分块对角权重，最后一块是 $Q_f$。把名义输入也按时间堆成列向量 $\bar{\mathbf{U}}$，对应代码的 `U'`。展开 1.16 的目标，得到二次规划（QP）。

$$
\min_{\Delta\mathbf{U}}\ \tfrac12\Delta\mathbf{U}^\top H_{\mathrm{QP}}\Delta\mathbf{U}+\mathbf{f}^\top\Delta\mathbf{U},\qquad
H_{\mathrm{QP}}=S^\top\bar Q S+I_H,\quad \mathbf{f}=S^\top\bar Q\mathbf{E}+\bar{\mathbf{U}}.
$$

从 $S$ 中取出位置行 $S_y$，则 $-0.35\le\mathbf{E}_y+S_y\Delta\mathbf{U}\le0.35$。再加上输入限制 $-4.5\le\bar{\mathbf{U}}+\Delta\mathbf{U}\le4.5$。以上不等式逐元素成立，合并为 $C\Delta\mathbf{U}\le\mathbf{b}$，共有 152 行。线性模型下，一次求解已经包含全部未来采样点的边界。

[`feedback.m`](../+lab/+constrained/feedback.m)利用 Hessian $H_{\mathrm{QP}}$（`q.H`）正定，从驻点条件消去动作，得到 $\Delta\mathbf{U}=-H_{\mathrm{QP}}^{-1}(\mathbf{f}+C^\top\boldsymbol{\lambda})$。代码用线性方程求解，逐次加入违反量最大的约束，移除先降到零的乘子。检查原始可行性、驻点条件和互补残差，对应 1.6 的 KKT 条件。这个小型活动集实现针对课堂例题，遇到相关约束或迭代超限会报告局部 QP 未解决。

## 装回阻力，一次近似能用多远？

恢复 $-0.25v\lvert v\rvert$。阻力项对速度的导数为 $-0.5\lvert v\rvert$。初始指令全零，名义速度也为零，第一轮线性化因此恰好等同于刚才的无阻力模型。图 A 的虚线对应同一串指令在两个模型里的表现。

[序列二次规划（SQP）](../+lab/+constrained/sqp.m)将动作修正加回去，沿非线性模型重新推演，再围绕新轨迹求下一次 QP。与 1.7 的 iLQR 一样，这里用一阶动力学和 Gauss–Newton 曲率。不同之处在于每次 QP 都显式包含整个窗口的边界。本例接受完整步长，更困难的初值可能需要线搜索、信赖域或可行性恢复。

| 已解 QP 数 | 执行代价 J | 线性预测与非线性回放的最大位置差（m） | 回放最大越界（m） |
|---:|---:|---:|---:|
| 1 | 337.48 | 0.48451 | 0.12380 |
| 2 | 167.11 | 0.00703 | 0.00101 |
| 3 | 167.19 | $4.20\times10^{-5}$ | $1.34\times10^{-6}$ |
| 7 | 167.19 | $1.40\times10^{-15}$ | $4.44\times10^{-16}$ |

图 C 对照 1.16 的增广拉格朗日 iLQR。两个解的最大指令差为 $8.1\times10^{-7}$ m/s²。两条求解路径在这道题上趋于同一组动作，尚不能据此证明非线性问题的全局最优性。

## 三种停止原因

| 记录 | 能下的结论 |
|---|---|
| `r.once` | 用完一轮预算。局部 QP 满足约束，非线性回放越界，增加预算后可以继续改。 |
| `r.sqp` | 同时达到本例的最大动作更新量与回放可行性容差。 |
| `r.unreachable` | 换初态后，第一拍所有合法动作都到不了要求的区间。 |

图 D 的新初态为 $y=0.33$ m，$v=1$ m/s。把输入上下限分别代入离散模型，下一拍可达区间为 $[0.4063,0.4513]$ m，目标区间约 $[-0.3487,0.3513]$ m。两个区间不相交，给再多次迭代也无法通过。能证明这一点的是可达性计算。单独一次局部求解失败无法给出这种结论。

```matlab
q = r.once.first;
disp([q.primal,q.stationarity,q.complementarity])
disp([r.unreachable.reach;r.unreachable.gate])
disp(r.maxDifference)
```

既然第一轮从零动作开始会差这么多，如果从上一拍已经改过的计划开始呢？[下一节](lesson-1.18.md)让控制器在飞行中每次只解一个 QP。
