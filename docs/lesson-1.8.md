# 1.8　起摆与接管

[课程目录](curriculum.md#s1-8) · [符号约定](notation.md) · [上一节　自己求起摆动作](lesson-1.7.md) · [MATLAB 入口](../chapter1_08.m) · [下一节　杆长辨识](lesson-1.9.md)

**杆离直立只差 0.2 rad。现在把控制权交给直立 LQR，合适吗？** 先分别想象两根杆。一根慢慢靠近顶部，另一根正以六倍多的速度冲过去。即使最后都能站稳，小车要跑多远？

```matlab
[r,fig] = chapter1_08();
disp(r.summary)
lab.cartpole.replay(r)           % 从静止起摆，默认只按角度接管
```

![上排为从最低点起摆时的角度和能量误差，圆圈标出首次接管。下排为高速接近直立时的角度和小车位置，虚线代表行程评分线。](lesson-1.8-results.png)

## 从关节电机换到小车

1.7 直接命令摆轴力矩。现在摆轴可以自由转动，只有小车上的水平推力 $u$ 可控。选状态 $\mathbf{x}=[p,\theta,v,\omega]^\top$，分别为车位、摆角、车速和角速度。$\theta=0$ 朝下，$\theta=\pi$ 朝上，目标是 $\mathbf{x}_{\mathrm{ref}}=[0,\pi,0,0]^\top$。控制器每 50 ms 读一次完整状态。

**本组沿用原 Cart-pole 的归一化参数。** [标称模型](../+lab/+cartpole/nominal_model.m)取 $m_c=m_p=1$ kg，$\ell=1$ m，$g=1$ m/s²。上一组单摆用了 $9.81$ m/s²，两组起摆时间不能直接比较。这里也不把课堂参数当作实车标定值。

忽略摩擦，[连续动力学](../+lab/+cartpole/cartpole_ct.m)可写为

$$
\begin{bmatrix}
m_c+m_p & m_p\ell\cos\theta\\
m_p\ell\cos\theta & m_p\ell^2
\end{bmatrix}
\begin{bmatrix}\ddot p\\\ddot\theta\end{bmatrix}
=\begin{bmatrix}
u+m_p\ell\omega^2\sin\theta\\-m_pg\ell\sin\theta
\end{bmatrix}.
$$

从第二行看，$\ell\ddot\theta=-g\sin\theta-\ddot p\cos\theta$。推车通过支点加速度影响摆杆。摆水平时 $\cos\theta=0$，瞬时改变小车加速度对角加速度的直接作用消失。这也是为什么不能直接复用 1.7 的力矩序列。

## 先让摆获得足够能量

以下控制律只用于上面的单位参数。用相对小车支点的摆动能量衡量起摆进度，势能零点选在水平位置。

$$
E=\tfrac12\omega^2-\cos\theta,\qquad E^*=1,\qquad
\dot E=-\omega\cos\theta\,\ddot p.
$$

令 $e_E=E-E^*$，先选期望加速度 $a=7\omega\cos\theta\,e_E-p-v$，再由两行动力学消元求推力

$$
u=(2-\cos^2\theta)a-\sin\theta\cos\theta-\omega^2\sin\theta .
$$

只看能量项，$\tfrac{d}{dt}(e_E^2/2)=-7(\omega\cos\theta)^2e_E^2\le 0$。额外的 $-p-v$ 把小车往回拉，能量误差因此可能暂时增大。图 B 也能看到这种起伏。起点完全静止时，能量项本身为零，第一拍给 $a=0.1$ m/s² 打破对称。

[参考生成器](../+lab/+cartpole/generate_ref_traj.m)保留原来的显式欧拉离散方式，先生成一条可重复的起摆记录。就像 1.4 所示，数值积分也会影响能量。后续用 RK4 执行时要重新检查轨迹，不能把这条记录当成精确解。

## 什么时候切到平衡反馈

在直立点线性化，沿用 1.1 的离散 LQR，取 $Q=I_4,R=1$。一旦满足条件就锁定 $u_k=-K(\mathbf{x}_k-\mathbf{x}_{\mathrm{ref}})$，此后不再切回能量控制。两组只改变首次接管条件。

- **只看角度**时，要求 $\lvert\theta-\pi\rvert<0.6$ rad。
- **同时看角速度**时，还要求 $\lvert\omega\rvert<0.4$ rad/s。按当前的欧拉步长，这意味着下一拍的角度增量小于 0.02 rad。

阈值是课堂假设。为看清行程代价，另设一条评分线，要求全程 $\lvert p\rvert\le 2$ m。模拟器不设碰撞。`settled` 要求最后 1 s 的四个状态误差按各自单位都不超过 0.01。`success` 还要求没越过行程线。

| 初始条件 | 只看角度接管 | 双条件接管 | 最大绝对车位，角度组 / 双条件组 |
|---|---:|---:|---:|
| 静止下垂，先起摆 | 7.95 s | 8.15 s | 1.916 / 1.916 m |
| $\theta=\pi-0.2$，$\omega=0.2$ | 0 s | 0 s | 0.0046 / 0.0046 m |
| $\theta=\pi-0.2$，$\omega=1.3$ | 0 s | 10.20 s | 2.369 / 1.090 m |

后两行车位和车速都为零，从第一拍就判断接管，省去启动推力。六次运行最终都能站稳。高速组若立即接管，小车会越过评分线。多看角速度能省行程，却让摆杆经历一次很大的摆动，明显延迟接管。图 C 画连续角度，方便看出途中转过的弧度。只有最终稳定要求时，立即接管也有吸引力。

## 自己改变一个条件

```matlab
r.replay.trace = r.runs(3,2);
r.replay.title = "Fast arrival | angle and speed";
lab.cartpole.replay(r)
a = lab.examples.cartpole_switch(1.5);
disp(a.summary(5:6,:))            % 1.3 rad/s 现在也能立即接管
```

沿用原参考的第一行第一组，`r.runs(1,1).X` 与 `U` 就是后面使用的状态与力序列。它们可给 iLQR 提供跟踪目标与初值。若执行时轨迹偏离，先在 [1.9](lesson-1.9.md) 检查离散误差与模型参数。
