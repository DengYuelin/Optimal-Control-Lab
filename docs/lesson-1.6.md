# 1.6　一拍动作的长期影响

[课程目录](curriculum.md#s1-6) · [符号约定](notation.md) · [上一节　沿起摆轨迹纠偏](lesson-1.5.md) · [MATLAB 入口](../chapter1_06.m) · [下一节　自己求起摆动作](lesson-1.7.md)

**把第一拍力矩从 0 增加到 0.1 N·m，后面 59 拍一律不动。** 第一拍多花了一点力，但 3 s 后的位置也跟着变了。这一改到底值不值？如果把 60 个动作都问一遍，需要从头跑 60 次吗？

## 从给定路线到给定目标

沿用 1.5 的半隐式欧拉，采样周期 0.05 s。现在只给初态 $\mathbf{x}_1=[0,0]^\top$ 和直立目标 $\mathbf{x}_{\mathrm{ref},k}=[\pi,0]^\top$。摆从静止下垂出发，关节力矩暂不限幅。1.6 和 1.7 共用[同一道题](../+lab/+examples/pendulum_target.m)。

设 $H=60$，$N=61$，$\mathbf{x}_{k+1}=F(\mathbf{x}_k,u_k)$，$\mathbf{e}_k=\mathbf{x}_k-\mathbf{x}_{\mathrm{ref},k}$，代价为

$$
J(\mathbf{U})=\sum_{k=1}^{H}\underbrace{\tfrac12(\mathbf{e}_k^\top Q\mathbf{e}_k+R u_k^2)}_{\ell_k}
   +\underbrace{\tfrac12 \mathbf{e}_N^\top Q_f\mathbf{e}_N}_{\phi(\mathbf{x}_N)}.
$$

取 $Q=\operatorname{diag}(5,1)$，$R=0.5$，$Q_f=\operatorname{diag}(300,30)$。过程也鼓励接近直立，动作项按完整力矩计分。代码里 `p.Xref` 每列都写着目标，摆不可能一开始就在那里。

为检查不同角度处的导数，先试一串 $u_k=1.5\sin(\pi t_k)$ N·m。它只用来产生一条运动记录。**本节检查沿这条记录的梯度，求最优动作留到下一节。**

```matlab
[r,fig] = chapter1_06();
disp(r.summary)
disp(r.kick([11 22 31],:))       % 首拍分别改变 -1、+0.1、+1 N·m
```

![第一拍变化会改变末端角度和总成本。左下对照直接项、协态梯度和中心差分，右下显示差分步长过大或过小带来的误差。](lesson-1.6-results.png)

## 先做一个可以验算的预测

原始总代价约为 2386.6。首拍的直接导数 $R u_1=0$，但实测总代价导数约为 **−5.104 / (N·m)**。图 A、B 对应下面的实验。每次都从原初态重新推演，改变的是首拍力矩本身，后续没有反馈替我们补偿。

| 首拍改变量（N·m） | 末端角度改变量（rad） | 一阶预测 $\Delta J$ | 非线性推演 $\Delta J$ |
|---:|---:|---:|---:|
| −1.0 | −0.002127 | +5.104 | +5.423 |
| +0.1 | +0.000217 | −0.5104 | −0.5072 |
| +1.0 | +0.002209 | −5.104 | −4.789 |

多给 0.1 N·m，直接力矩代价增加 $\tfrac12\times0.5\times0.1^2=0.0025$，整段代价却降低约 0.5072。多出来的收益来自后续状态。改动放大后，一阶预测也开始偏离实际。

## 第一步，确认一拍的导数

在当前运动记录的每一个点，先对实际执行的离散函数求导。沿用 1.5 的 $a_k=-(g/\ell)\cos\theta_k$，有

$$
[A_k\ B_k]=\frac{\partial F}{\partial(\theta,\omega,u)}
=\begin{bmatrix}
1+h^2a_k & h & h^2/I\\
h a_k    & 1 & h/I
\end{bmatrix}.
$$

右上角的 $h^2/I$ 表示力矩在这一拍已经改变角度。若用显式欧拉的雅可比配半隐式欧拉的推演，这一项会漏掉。

[实验代码](../+lab/+examples/pendulum_gradient.m)调用同一个 `obj.step` 两次。第一次取手推的 $A,B$。第二次只执行计算下一状态的算式，把输入换成[携带切向量的双数](../+lab/+examples/Dual.m)。分别给角度、速度和力矩附上单位矩阵的三行。乘法自动传播 $d(ab)=b\,da+a\,db$，正弦自动传播 $d(\sin a)=\cos(a)\,da$。输出的两行切向量就是单步雅可比。

这是前向自动微分。实现只覆盖这条单摆算式用到的运算，不依赖额外工具箱。60 拍全部元素的最大绝对差约为 $1.1\times10^{-16}$。

## 第二步，沿时间倒推协态

在离散优化问题里，每个 $\mathbf{x}_{k+1}$ 都受上一拍动力学约束。给每条等式配一个乘子 $\boldsymbol{\lambda}_{k+1}$，采用如下符号约定

$$
\mathcal{L}=J+\sum_{k=1}^{H}\boldsymbol{\lambda}_{k+1}^\top
\left(F(\mathbf{x}_k,u_k)-\mathbf{x}_{k+1}\right).
$$

对末端 $\mathbf{x}_N$ 和中间状态求驻值条件，可以消去状态变化对总代价的间接影响。再对动作求导，就得到

$$
\begin{aligned}
\boldsymbol{\lambda}_N &= Q_f\mathbf{e}_N,\\
\boldsymbol{\lambda}_k &= Q\mathbf{e}_k+A_k^\top \boldsymbol{\lambda}_{k+1},\\
g_k=\frac{dJ}{du_k} &= Ru_k+B_k^\top \boldsymbol{\lambda}_{k+1}.
\end{aligned}
$$

- $\boldsymbol{\lambda}_k$ 是从这一拍开始、后续动作固定时，剩余代价对当前状态的敏感度。末端先算好，再从 $k=H$ 递推到 $k=1$。初态已固定，$\boldsymbol{\lambda}_1$ 可用于分析初态变化。
- $Ru_k$ 是当前动作的直接代价导数。$B_k^\top \boldsymbol{\lambda}_{k+1}$ 是动作经过下一状态影响未来的部分。图 C 给出直接项和两者之和。
- 这组方程来自离散等式约束的 KKT 条件，也可以用离散极小值原理（PMP）的哈密顿量 $\mathcal{H}_k=\ell_k+\boldsymbol{\lambda}_{k+1}^\top F$ 来读。协态取 $\nabla_{\mathbf{x}}\mathcal{H}_k$，梯度取 $\partial_u\mathcal{H}_k$。在无约束的可微局部最优解处还需 $g_k=0$。当前试验序列离驻点很远。

一次正向保存轨迹、一次反向传递协态，就能同时得到 60 个梯度。这和 1.5 的倒推都用到了 $A_k,B_k$。1.5 要为偏差选反馈，此处只问**后续指令固定时**，改变一拍的后果。

## 第三步，用独立的整段推演核验

沿只改变第 $k$ 个动作的单位方向 $\mathbf{d}_k$ 各加减一次 $\epsilon$，每次都重新计算 60 拍和终端代价。

$$
g^{\mathrm{FD}}_k=\frac{J(\mathbf{U}+\epsilon\mathbf{d}_k)-J(\mathbf{U}-\epsilon\mathbf{d}_k)}{2\epsilon}.
$$

每种步长需要 120 次整段推演。图 D 所示的扫描专门用于验算。取 $\epsilon=10^{-4}$ N·m 时，60 个分量的最大绝对差约为 $4.0\times10^{-9}$。步长减到 $10^{-9}$ 后，差值反而增至约 $4.3\times10^{-4}$。步长过大时受非线性影响，过小时相近的总代价相减损失有效数字。

```matlab
disp(r.manual(:,:,21))            % 1.00 s 的手推雅可比
disp(r.auto(:,:,21))              % 同一步的前向自动微分
disp([r.direct(1),r.future(1),r.gradient(1)])
disp(r.sweep)
z = lab.examples.pendulum_gradient(zeros(1,60));
disp(z.summary)                   % 换成下一节的零力矩起点
```

图 B 已经说明，知道下降方向仍然要决定走多远。[下一节](lesson-1.7.md)利用局部二次模型同时改进 60 拍力矩，再交给非线性模型检验。
