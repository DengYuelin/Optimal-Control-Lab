# 1.2　跟车与抗恒力

[课程目录](curriculum.md#s1-2) · [符号约定](notation.md) · [上一节　限时停车与 LQR](lesson-1.1.md) · [MATLAB 入口](../chapter1_02.m) · [下一节　读数不等于位置](lesson-1.3.md)

**目标车开始加速的瞬间，跟车误差恰好为零。此时该不该给力？** 再想另一种情形。目标车已经停稳，我们的小车却被一股持续的力推着走。两种情况都需要用力，控制器从哪里知道该给多少？

## 先把两个问题分开

沿用 1.1 的质量、采样周期、状态和力输入。仍能读到真实位置和速度。把期望车距吸收到给定的参考位置里，$\mathbf{x}_{\mathrm{ref},k}$ 表示本车此刻应有的位置和速度。两车初始相对误差为零。

```matlab
[r,fig] = chapter1_02();
disp(r.tracking.scores)    % 仅跟车，4 s
disp(r.bias.scores)        % 仅抗恒力，10 s
disp(r.summary)            % 同时跟车和抗恒力，10 s
```

![上排展示已知目标运动时的跟车和首拍力，下排展示恒力扰动时的停车偏差和同时跟车时的四种误差曲线。](lesson-1.2-results.png)

| 对照 | 保持相同 | 改动 | 先看哪里 |
|---|---|---|---|
| 图 A、B | 参考、初态、反馈增益 | 是否加上参考力 | 图 B 的第一个采样间隔 |
| 图 C | 静止目标、1 s 时出现的 +1 N 外力 | 是否增广积分状态并重新设计增益 | 10 s 的位置与指令 |
| 图 D | 目标运动与外力同时存在 | LQR、LQI 各自开关前馈 | 起步滞后和最后停偏是否同时消失 |

## 目标怎样动，决定了前馈怎么给

我们先给一条小车确实能执行的参考。起点为 $[0,0]^\top$，第 1 秒施加 +1 N，第 2 秒施加 −1 N，随后保持零。把力送进[同一个一步模型](../+lab/+systems/double_integrator.m)，得到每一拍的 $\mathbf{x}_{\mathrm{ref},k}$。1 s 时车在 0.5 m 处，速度 1 m/s。2 s 时恰好停在 1 m 处。

令 $\mathbf{e}_k=\mathbf{x}_k-\mathbf{x}_{\mathrm{ref},k}$。把实际和参考的状态方程相减，未知外力记作 $d_k$。

$$
\mathbf{x}_{\mathrm{ref},k+1}=A\mathbf{x}_{\mathrm{ref},k}+Bu_{\mathrm{ref},k},\qquad
\mathbf{e}_{k+1}=A\mathbf{e}_k+B(u_k-u_{\mathrm{ref},k}+d_k).
$$

只用反馈 $u_k=-K\mathbf{e}_k$ 时，第一拍因误差为零而输出 0 N。下一拍参考车已经动了，小车才开始追。加上前馈后，

$$
u_k=u_{\mathrm{ref},k}-K\mathbf{e}_k,\qquad \mathbf{e}_{k+1}=(A-BK)\mathbf{e}_k+Bd_k.
$$

第一拍直接给 +1 N。若模型准确、初始误差为零、没有外力，误差会一直保持为零。图 A 的目标与前馈曲线重合。位置均方根误差从 6.64 cm 降到 0。此时[评分函数](../+lab/getCost.m)的 $J=0$，因为动作项惩罚的是 $u_k-u_{\mathrm{ref},k}$。执行器的峰值力仍有 1 N。

[原跟踪实验](../+lab/+examples/double_integrator.m)沿参考逐拍递推反馈增益。这里 $A,B$ 固定，终端权重又是 $P_\infty$，所以每一拍都得到 1.1 的固定增益。把前馈开关作为唯一变量就能解释两条曲线的差别。

## 目标静止，为什么 LQR 会停偏

从原点静止出发，1 s 后叠加 +1 N 的持续外力。控制器事先不知道外力的大小和出现时刻。最终若速度为零，合力也必须为零。对固定反馈，有

$$
0=-K_p e_{p,\mathrm{ss}}+d,\qquad
e_{p,\mathrm{ss}}=\frac{d}{K_p}=\frac{1}{7.1542}\ \mathrm{m}\approx 13.98\ \mathrm{cm}.
$$

图 C 的红线停在这个位置。此时反馈要靠 13.98 cm 的位置误差才能持续给出 −1 N。单纯提高位置增益可以减小偏差，也会改变瞬态和用力。

让控制器记住过去的偏差。只对位置误差积分，令 $C=[1,0]$，$\eta_1=0$，先用旧的积分量 $\eta_k$ 出力，再更新积分。

$$
\eta_{k+1}=\eta_k+hC\mathbf{e}_k,\qquad
u_k=u_{\mathrm{ref},k}-K_x\mathbf{e}_k-K_i \eta_k.
$$

把 $[\mathbf{e}_k^\top,\eta_k]^\top$ 看作新状态，无扰动时的设计矩阵是

$$
A_a=\begin{bmatrix}A&0\\ hC&1\end{bmatrix},\quad
B_a=\begin{bmatrix}B\\0\end{bmatrix},\quad
Q_a=\operatorname{diag}(16,1,25).
$$

[积分型 LQR（LQI）](../+lab/+control/integral_lqr.m)对这个增广系统再做一次 LQR，得到 $[K_x,K_i]=[11.9477,5.1050,8.7129]$。原来两个反馈系数也变了。闭环稳定且能提供足够的力时，积分量最终保持常数，位置误差趋于零。积分记忆此时承担抵消外力所需的指令。默认实验在 10 s 时还剩约 $2.64\times10^{-6}$ m 的偏差。

## 同时跟车和抗恒力

沿用给定的加减速动作。1 s 时恰好开始减速，同时出现 +1 N 外力，随后外力一直存在。看图 D 时先对比同一种反馈开关前馈，再比较稳定后的位置。

| 反馈 | 参考前馈 | 10 s 内位置 RMSE | 末端偏差 | 指令 RMS |
|---|---|---:|---:|---:|
| LQR | 关 | 14.29 cm | +13.98 cm | 1.182 N |
| LQR | 开 | 12.70 cm | +13.98 cm | 1.140 N |
| LQI | 关 | 5.59 cm | −0.0024 mm | 1.222 N |
| LQI | 开 | 2.40 cm | +0.0026 mm | 1.148 N |

**前馈利用已知的参考运动，积分利用持续出现的误差。** 同样是 +1 N，写在参考里的力从第一拍就知道。未知外力只能在它影响小车之后才被反馈发现。这里暂不考虑饱和，实际执行器若长时间顶到上限，还要防止积分继续累积。

## 把外力反过来

```matlab
[rev,f] = chapter1_02('off',-1);
disp([rev.design.predictedOffset, rev.bias.runs(1).X(1,end)])
disp([rev.bias.runs(2).integral(end), rev.bias.runs(2).U(end)])
delete(f)
```

先猜两个符号。固定增益组的末端偏差应翻到负侧，LQI 最后的指令应接近 +1 N。还可以运行 `chapter1_02('on',0)`，看图 D 的哪两条线会重合。

上面的积分器一直在积累真实位置误差。如果编码器本身多报了 15 cm，控制器会把车推向哪里？[下一节](lesson-1.3.md)撤掉速度计，检查状态信息从哪里来。
