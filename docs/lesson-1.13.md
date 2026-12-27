# 1.13　四个桨能控制什么？

[课程目录](curriculum.md#s1-13) · [符号约定](notation.md) · [上一节　何时改计划？](lesson-1.12.md) · [MATLAB 入口](../chapter1_13.m) · [下一节　怎样表示姿态误差？](lesson-1.14.md)

**一架 1 kg 的四旋翼已经悬停。把机身向前倾 15°，总推力还保持 9.81 N，能在原来的高度平移吗？** 先从侧面看图 D，想清楚推力箭头里还有多少分量能抵消重力。

```matlab
[r,fig] = chapter1_13();
disp(r.model.mix)
disp(r.summary)
lab.quad.replay(r)                % 橙色桨标出机头，虚线为不补偿时的轨迹
```

![前后俯仰产生水平加减速。总推力固定时，机身倾斜使竖直推力不足。增加总推力后，飞行器回到悬停。](lesson-1.13-results.png)

## 先看纵向剖面

世界坐标系的 $z$ 轴向上。悬停时机头朝世界 $x$ 轴正向，机体 $y$ 轴向左，$z$ 轴向上。四个桨的推力都沿机体 $z$ 轴。在 $x$–$z$ 平面内，让机身绕 $y$ 轴转过正角度 $\theta$，机头向下，总推力 $F$ 向前倾。

$$
m\ddot x=F\sin\theta,\qquad m\ddot z=F\cos\theta-mg.
$$

倾角 15° 时若保持 $F=mg$，竖直加速度约为 −0.334 m/s²。要保持高度，得提高到 $F=mg/\cos\theta\approx10.16$ N，这时水平加速度是 $g\tan\theta$。**倾斜产生水平分力，同时消耗竖直推力余量。** 和 [1.8](lesson-1.8.md) 只能推车来改变摆角类似，这里的水平位置也要通过另一个自由度来控制。

## 再把四个输入接回三维刚体

[教学机型](../+lab/+quad/model.m)取质量 1 kg，重力加速度 9.81 m/s²，臂长 $\ell=0.18$ m，惯量 $J_{\mathrm{B}}=\operatorname{diag}(0.012,0.012,0.022)$ kg·m²。相邻桨反向旋转，偏航反扭矩与推力之比取 $c=0.015$ m。忽略阻力、电机响应和地面效应。这些数值用于仿真。

桨按前、左、后、右编号。以左桨为例，作用点为 $(0,\ell,0)$，向上推 $f_2$ 产生正滚转力矩 $\ell f_2$。把四个桨的贡献相加就得到分配矩阵。

$$
\begin{bmatrix}F\\ \tau_x\\ \tau_y\\ \tau_z\end{bmatrix}
=
\begin{bmatrix}
1&1&1&1\\
0&\ell&0&-\ell\\
-\ell&0&\ell&0\\
c&-c&c&-c
\end{bmatrix}
\begin{bmatrix}f_1\\ f_2\\ f_3\\ f_4\end{bmatrix}.
$$

悬停时每桨推力为 2.4525 N。后桨多推一点、前桨等量少推一点，可以保持总力不变并产生正俯仰力矩。图 C 里左右两桨等大，前后两桨的差负责改变俯仰角速度。求出分配解后还得检查每桨是否在 0–4.5 N 之间。

把从机体系到世界系的旋转记为 $R_{\mathrm{WB}}$，惯量矩阵记为 $J_{\mathrm{B}}$。位置 $\mathbf{p}$ 和速度 $\mathbf{v}$ 都在世界系表达，角速度 $\boldsymbol{\omega}$ 和力矩 $\boldsymbol{\tau}$ 在机体系表达。令 $\mathbf{e}_3=[0,0,1]^\top$，则

$$
\dot{\mathbf{p}}=\mathbf{v},\qquad m\dot{\mathbf{v}}=F R_{\mathrm{WB}}\mathbf{e}_3-mg\mathbf{e}_3,\qquad
\dot R_{\mathrm{WB}}=R_{\mathrm{WB}}[\boldsymbol{\omega}]_\times,\qquad
J_{\mathrm{B}}\dot{\boldsymbol{\omega}}=\boldsymbol{\tau}-\boldsymbol{\omega}\times(J_{\mathrm{B}}\boldsymbol{\omega}).
$$

这里 $[\boldsymbol{\omega}]_\times\mathbf{a}=\boldsymbol{\omega}\times\mathbf{a}$。六个自由度对应三维位置和三维朝向。四个独立输入直接决定总推力和三个力矩，平移加速度的方向由姿态决定。[离散推演](../+lab/+quad/step.m)用单位四元数保存 $R_{\mathrm{WB}}$，用中点角速度更新姿态，用半步方向计算推力，再积分位置和速度。

`X(:,k)` 存第 $k$ 拍状态 $\mathbf{x}_k=[\mathbf{p}_k^\top,\mathbf{q}_k^\top,\mathbf{v}_k^\top,\boldsymbol{\omega}_k^\top]^\top$。`U(:,k)` 存四个桨的推力 $\mathbf{u}_k=[f_{1,k},f_{2,k},f_{3,k},f_{4,k}]^\top$，单位 N。分配矩阵把它映射为总推力（N）与力矩（N·m）。第一拍 $t_1=0$，第 51 拍 $t_{51}=0.50$ s。

## 实验　让机头先压低，再抬起

从 1 m 高度静止开始，前 0.5 s 悬停。随后按图 A 先向前倾，再反向倾斜刹车，2.5 s 回到水平，再观察 0.5 s。仿真每 10 ms 发一组推力。两次侧移的俯仰力矩相同，只在补偿组用每个区间中点的计划俯仰角调整总推力。三组都用同一套三维动力学。

| 试验 | 水平位移（m） | 高度变化（m） | 末端竖直速度（m/s） | 单桨峰值（N） |
|---|---:|---:|---:|---:|
| 保持悬停 | 0 | 0 | 0 | 2.453 |
| 倾斜，总力固定 | 1.275 | −0.385 | −0.257 | 2.592 |
| 倾斜，补偿总力 | 1.304 | 约 0 | 约 0 | 2.679 |

图 E 中机身回到水平后，固定总力组还在下降。此时竖直加速度回到了零，之前积累的下降速度仍在。补偿组能准确保持高度，是因为这次前馈使用了与仿真一致的俯仰运动，没有风和模型偏差。

```matlab
wrench = r.model.mix*r.runs(3).U;
disp(wrench(:,51))                       % 开始前倾的第一拍
lab.quad.replay(r,struct('time',1.0))     % 峰值俯仰时刻
```

如果遇到扰动，需要把实际姿态和计划姿态相减做反馈。[下一节](lesson-1.14.md)用同一架飞机检查这种“相减”应当怎样定义。
