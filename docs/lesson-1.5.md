# 1.5　沿起摆轨迹纠偏

[课程目录](curriculum.md#s1-5) · [符号约定](notation.md) · [上一节　自由摆的能量](lesson-1.4.md) · [MATLAB 入口](../chapter1_05.m) · [下一节　一拍动作的长期影响](lesson-1.6.md)

**已经知道哪一串力矩能把单摆送到顶部。如果释放时多偏了 0.05 rad，还能照着做吗？** 先给一条可执行的轨迹，观察三种反馈，再保持控制器不变，逐步降低电机能力。

```matlab
[r,fig] = chapter1_05();
disp(r.tracking.scores)
disp(r.summary)
lab.examples.replay_pendulum(r)
```

![上排比较重放、固定反馈和时变反馈及其角度增益。下排比较力矩限幅、请求与实际力矩，以及直立点附近单独释放的结果。](lesson-1.5-results.png)

图 A 到 C 暂不限力矩。图 D、E 和回放只改变 TVLQR 的力矩上限。图 F 把摆直接放在直立点附近，单独测试平衡能力。

## 一条能逐拍执行的参考

在最低点静止起步，2 s 内转到直立，再保持到 5 s。用平滑曲线指定角度，$\tau=\min(t/(2\,\mathrm{s}),1)$。

$$
\theta_{\mathrm{ref}}(t)=\pi(10\tau^3-15\tau^4+6\tau^5).
$$

角度曲线本身还不够。1.4 的半隐式欧拉用下一拍的速度更新角度，因此可以倒推每拍的速度和所需力矩。取 $\omega_{\mathrm{ref},1}=0$，

$$
\omega_{\mathrm{ref},k+1}=\frac{\theta_{\mathrm{ref},k+1}-\theta_{\mathrm{ref},k}}{h},\qquad
u_{\mathrm{ref},k}=I\frac{\omega_{\mathrm{ref},k+1}-\omega_{\mathrm{ref},k}}{h}
          +mg\ell\sin\theta_{\mathrm{ref},k} .
$$

[原参考生成器](../+lab/+examples/pendulum_tracking.m)按这个顺序计算。两秒时角度到达 $\pi$，再经过一拍保持不动后，离散速度也为零。参考的峰值力矩约 **10.62 N·m**。它满足离散动力学，电机还得给得出这些力矩。

## 从直立 LQR 到 TVLQR

沿用 1.2 的思路，前馈负责产生计划动作，反馈修正偏差。令 $\mathbf{e}_k=\mathbf{x}_k-\mathbf{x}_{\mathrm{ref},k}$，$\Delta u_k=u_k-u_{\mathrm{ref},k}$，对半隐式离散映射 $F$ 在每个参考点附近展开。

$$
\mathbf{e}_{k+1}\approx A_k\mathbf{e}_k+B_k\Delta u_k,\qquad
a_k=-\frac{g}{\ell}\cos\theta_{\mathrm{ref},k},
$$

$$
A_k=\begin{bmatrix}1+h^2a_k & h\\ h a_k & 1\end{bmatrix},\qquad
B_k=\frac{1}{I}\begin{bmatrix}h^2\\ h\end{bmatrix}.
$$

最低点附近，重力会把偏差拉回来。最高点附近，重力会放大偏差。线性化矩阵里的 $a_k$ 变了符号。1.1 的 [Riccati 递推](../+lab/+control/finite_lqr.m)仍然适用，这次每拍传入一页不同的 $A_k,B_k$。使用 $Q=\operatorname{diag}(5,1)$、$R=0.5$，终端权重取直立点无限时域的 $P_\infty$。

| 方案 | 指令 | 与上一组的差别 |
|---|---|---|
| 重放 | $u_{\mathrm{ref},k}$ | 只给同一串前馈力矩 |
| 直立 LQR | $u_{\mathrm{ref},k}-K_{\mathrm{up}}\mathbf{e}_k$ | 从起点起就使用最高点的固定增益 |
| TVLQR | $u_{\mathrm{ref},k}-K_k\mathbf{e}_k$ | 沿给定参考反推整串增益，执行时按时间取用 |

直立反馈为 $K_{\mathrm{up}}=[18.5731,5.5431]$，TVLQR 起始增益约为 $[0.8812,1.3260]$。图 C 中，摆进入直立保持段后两者重合。所有策略都在完整非线性模型上执行。

## 如何判断哪组跟得好

初始角度比参考多 0.05 rad，角速度偏差为零。图 A 的纯重放最终掉了下来。图 B 中固定反馈反而更快消掉了起始角度误差。

| 无力矩限制 | 角度 RMSE（rad） | 反馈修正 RMS（N·m） | 代价 J |
|---|---:|---:|---:|
| 纯重放 | 3.9898 | 0 | 约 11562 |
| 直立 LQR | 0.00937 | 0.16081 | 0.73381 |
| TVLQR | 0.01246 | 0.07961 | 0.25711 |

这里角度按参考指定的转向连续计数，跨过一圈也不折回。代价包括角度、角速度、终端误差以及**偏离前馈的力矩** $u_k-u_{\mathrm{ref},k}$。TVLQR 用较小的反馈修正换取较低的总代价。实际总力矩的 RMS 则分别约为 4.00 和 4.02 N·m，不能据此说电机总用力减半。

## 只改电机上限

沿用同一条参考与同一串 TVLQR 增益。每一拍先算请求 $u_k$，再把限幅后的力矩送入单摆，下一拍用真实到达的状态继续反馈。图 E 以 8 N·m 为例。

| 电机上限 | 100 拍中限幅次数 | 请求峰值（N·m） | 最大角度偏差（rad） | 5 s 角度偏差绝对值（rad） |
|---|---:|---:|---:|---:|
| 不限 | 0 | 10.78 | 0.050 | 约 0.00000052 |
| 8 N·m | 21 | 16.99 | 0.584 | 0.000138 |
| 6 N·m | 92 | 61.21 | 3.069 | 3.062 |

8 N·m 时，摆在中途落后，后来仍能逐渐恢复直立。6 N·m 时，请求变得很大，实际力矩却始终受限。这个结果说明这套参考和反馈在该上限下失效。允许重新选择起摆方式后，能否借助反复摆动到达顶部，仍是另一个问题。

图 F 用 2 N·m 单独测试直立平衡。离直立点 0.200 rad 释放，初始重力矩约为 1.95 N·m，尚有纠偏余量。偏到 0.225 rad，初始重力矩约 2.19 N·m，电机已无法立即将摆拉回。两点的 5 s 末端误差分别约为 $5.8\times10^{-6}$ 和 0.225 rad。这里只检查从静止释放的样本，不能把它当成完整的稳定区域。

## 自己动手

```matlab
[z,f] = chapter1_05('off',0);             % 从参考的准确起点释放
disp(z.tracking.scores)
disp(z.summary)
delete(f)
q = r.limited(2);
k = find(abs(q.U)>q.cap,1);
disp([r.tracking.problem.tseq(k),q.U(k),q.applied(k)])
```

去掉初始误差后，不限力矩组的前馈可以重现参考，但 8 N·m 组仍然会限幅。下一节撤掉给定的起摆轨迹。如果只改一拍力矩，怎么知道整段运动的代价会变多少？
