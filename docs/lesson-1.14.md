# 1.14　怎样表示姿态误差？

[课程目录](curriculum.md#s1-14) · [符号约定](notation.md) · [上一节　四个桨能控制什么？](lesson-1.13.md) · [MATLAB 入口](../chapter1_14.m) · [下一节　给了路径就能飞吗？](lesson-1.15.md)

**飞机没有换姿态，传感器只把四元数的四个分量同时取反。控制器应该改变推力吗？** 先固定同一个物理姿态比较两条指令，再把指令接入闭环，看这一拍的误差如何改变后续运动。

```matlab
[r,fig] = chapter1_14();
disp([r.naiveGap,r.localGap])
disp(r.summary)
disp(r.check)
lab.quad.replay(r)                % 橙色桨表示机头，右下显示航向
```

![同一姿态的两种四元数表示。直接取向量部分时，换符号导致前桨推力突变。相对旋转反馈保持一致。](lesson-1.14-results.png)

## 13 个数如何描述 12 维状态？

延续 [1.13](lesson-1.13.md) 的坐标系。姿态从机体系映射到世界系。以单位轴 $\mathbf{a}$ 和转角 $\alpha$ 表示旋转，四元数采用标量在前的排列

$$
\mathbf{q}=\left[\cos(\alpha/2),\ \mathbf{a}^\top\sin(\alpha/2)\right]^\top.
$$

转角多加 $2\pi$，四个分量同时取反，旋转效果完全一样。若直接计算 $\mathbf{q}-(-\mathbf{q})$，范数却是 2。另一个问题是 $\lVert\mathbf{q}\rVert=1$，四个数只有三个独立自由度。

| 量 | 存储 `X` | 反馈误差 | 表示 |
|---|---|---|---|
| 位置 | 1–3 | 1–3 | 世界系位置差 |
| 姿态 | 4–7 | 4–6 | 名义机体系中的局部转角向量 |
| 线速度 | 8–10 | 7–9 | 世界系速度差 |
| 角速度 | 11–13 | 10–12 | 对应机体轴上的角速度分量差 |

这里把机体角速度当作三个独立的体轴读数，逐分量跟踪。若目标给的是世界系角速度，需要先统一坐标。

## 把姿态相减与加回去

记名义姿态为 $\bar{\mathbf{q}}$。先做相对旋转 $\mathbf{q}_e=\bar{\mathbf{q}}^{-1}\otimes\mathbf{q}$，再选标量部分非负的等价符号。令 $\mathbf{q}_e=[q_{e,w},\mathbf{q}_{e,v}^\top]^\top$。其中 $\mathbf{q}_{e,v}$ 是四元数的向量部分，另用 $\mathbf{v}$ 表示线速度。局部旋转向量为

$$
\delta\boldsymbol{\phi}=\frac{2\operatorname{atan2}(\lVert\mathbf{q}_{e,v}\rVert,q_{e,w})}{\lVert\mathbf{q}_{e,v}\rVert}\mathbf{q}_{e,v}.
$$

零附近用 $2\mathbf{q}_{e,v}$ 取极限。反过来，将 $\delta\boldsymbol{\phi}$ 的长度当旋转角、方向当旋转轴，用半角公式得到 $\mathbf{q}_\delta$，再右乘 $\bar{\mathbf{q}}\otimes\mathbf{q}_\delta$。对整个状态，[`difference`](../+lab/+quad/difference.m) 返回 $\delta\mathbf{x}=\mathbf{x}\boxminus\bar{\mathbf{x}}$，[`offset`](../+lab/+quad/offset.m) 则按 $\mathbf{x}=\bar{\mathbf{x}}\boxplus\delta\mathbf{x}$ 加回扰动。

恰好相差 180° 时，正反两条最短路径同长。代码用绝对值最大分量的符号固定选择。这个约定让两种四元数表示给出一致的结果，仍无法让最短转角跨越 180° 时处处光滑。

## 实验一　符号什么时候会误导反馈？

在水平悬停点设计离散 LQR，用同一个 $4\times12$ 增益 $K$ 发出 $\mathbf{u}_k=\mathbf{u}_{\mathrm{hover}}-K\delta\mathbf{x}_k$。这里名义状态和目标都取悬停状态，$\delta\mathbf{x}_k=\mathbf{e}_k$。直观做法是取四元数之差的向量部分再乘 2，它在参考姿态为单位四元数、且读数也接近该符号时有正确的一阶尺度。另一组用相对旋转。

图 A 保持机身水平，航向从 −90° 扫到 90°，每次分别喂入 $\mathbf{q}$ 和 $-\mathbf{q}$。记录同一桨两次要求的差。直接取向量部分时，最大差值约 2.760 N，局部旋转法为零。

图 B、C 从偏航 35° 开始，每 20 ms 更新控制，在 $0.20\le t<0.60$ s 内只翻转测量的符号。真实姿态始终连续。第三组始终使用局部旋转且不翻转读数，用于对照。

| 控制方法 | 与第三组的最大指令差（N） | 3 s 时航向误差绝对值 |
|---|---:|---:|
| 向量部分，翻转 | 1.126 | 0.213° |
| 相对旋转，翻转 | 0 | 1.044° |
| 相对旋转，未翻转 | 0 | 1.044° |

只看最后一帧，第一组甚至更接近目标。沿图 C 往前看，灰色区间里机头却一度向偏差增大的方向转动。**这组实验的判据是等价状态能否产生同样的动作。** 直接比较末端误差会漏掉问题。

## 实验二　怎样在线性化时保持同一约定？

给定离散模型 $F$ 和名义下一拍 $\bar{\mathbf{x}}_{k+1}=F(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)$，定义局部转移

$$
\delta\mathbf{x}_{k+1}=F(\bar{\mathbf{x}}_k\boxplus\delta\mathbf{x}_k,\bar{\mathbf{u}}_k+\delta\mathbf{u}_k)\boxminus\bar{\mathbf{x}}_{k+1}
\approx A_k\delta\mathbf{x}_k+B_k\delta\mathbf{u}_k.
$$

[`linearize`](../+lab/+quad/linearize.m) 对 12 个状态方向和 4 个推力方向做中心差分，步长取 $10^{-5}$。用同一接口既能在悬停平衡点得到定常增益，也能沿任意轨迹得到逐拍变化的矩阵。

图 D 用另一组混合扰动直接检查非线性一步与线性近似之差。把扰动尺度从 0.5 减到 0.25，误差范数从 0.01079 降至 0.00270，约为四分之一。多个尺度都接近二次缩小，符合一阶模型的预期。这个范数混合各状态的数值，只用来检查收敛阶。

```matlab
disp([size(r.A);size(r.B)])          % 12×12 和 12×4
disp(r.check.errorNorm(1:end-1)./r.check.errorNorm(2:end))
disp(max(abs(r.runs(2).U-r.runs(3).U),[],'all'))
```

[下一节](lesson-1.15.md)把固定的悬停点换成一条会爬升、会转弯的三维轨迹，先做可行性检查，再用这套局部坐标跟踪。
