# 2.17 实验手册　从 Python 训练到 C++ 调用

[课程目录](curriculum.md) · [符号约定](notation.md) · [SAC 算法](../racing/lesson215/sac.py) · [采样与训练](../racing/lesson215/train.py) · [部署接口](../racing/lesson215/policy.hpp)

> 本手册对应 [2.17](lesson-2.17.md) 中的原始冻结策略。训练和复现目录沿用原实验 2.15 的编号，见[新旧编号对照](experiment-index.md)。

**已经知道赛道怎么弯，能否让一张网络自己决定什么时候收油？** 先看没有探索噪声的确定性输出，再把它放回同一辆车。要分开检查网络移植、训练域内的泛化和完整地图上的闭环表现。

## 1　策略每拍看见什么

控制周期为 40 ms。策略只接收后轴位置投影得到的带噪横向误差、航向误差、纵向速度、实际前轮角，以及当前和前方五处的中线曲率。地图查询用带噪里程。训练时在局部路径坐标直接注入独立高斯误差近似定位黑盒，五维标准差依次为 $0.02$ m、$0.02$ m、$0.01$ rad、$0.03$ m/s 和 $0.005$ rad，对应 $s,e_y,e_\psi,v_x,\delta$。这些是实验参数。策略看不到车轮力、实际附着系数、最优赛线、速度计划或未来动作。

| 网络输入 | 变换 |
|---|---|
| $\hat e_y$，左正 | 除以 0.2 m |
| $\hat e_\psi$，逆时针为正 | 除以 0.3 rad |
| $\hat v_x$ | 减去 2 m/s，再除以 2 m/s |
| $\hat\delta$，实际轮角的估计值 | 除以 0.25 rad |
| $\kappa(\hat s+d_i)$ | $\mathbf{d}=[0,0.3,0.6,1,1.6,2.4]^\top$ m，曲率单位 $\mathrm{m}^{-1}$，左弯为正 |

策略网络有两个 64 单元的 ReLU 隐藏层，输出两维高斯均值和两维对数标准差。训练时重参数化采样，再用 $\tanh$ 压到归一化动作 $\tilde{\mathbf{u}}=[\tilde u_1,\tilde u_2]^\top\in[-1,1]^2$。评测时关掉探索，用均值经过 $\tanh$ 得到确定性动作。映射到转向指令 $\delta_{\mathrm{req}}=-0.016+0.45\tilde u_1$ rad 和加速度指令 $a_{\mathrm{req}}=10\tilde u_2$ m/s²。这里的 2 m/s 是归一化中心，不会给策略指定目标速度。完整评测统一限制加速度到 ±6 m/s²，附加限幅也会改变策略能执行的动作。

## 2　怎样学习两个连续动作

训练中先读取 [RCA2 中线](../data/RCA2/centerline.csv) 的前两列几何坐标，翻转到课程行驶方向，按相邻切线变化计算曲率并做五点平滑。每个并行环境随机选择起步位置、轻微横向偏移和航向偏差。四分之一从静止开始，其余从 0 至 3.2 m/s 随机起步。每次重置都以相同概率在 $\mu=0.60,0.75$ 中选一种。使用 F1Tenth-INI 的 `car_dynamics_pacejka_jax`、`sim1` 参数和 `ODE:ks_pacejka` 混合模型，关闭车模内部速度环，四个 10 ms 物理步保持同一动作。

为批量训练，每 40 ms 在后轴切线坐标系下重建质心位置，调用原车模积分，再用局部常曲率圆弧近似更新 Frenet 坐标。训练环境以 $|e_y|>0.55$ m、$|e_\psi|>1.2$ rad 或 $v_x<-0.4$ m/s 作为失败，600 拍截断时保留价值自举。局部走廊省略了二维碰撞地图和整车轮廓。因此这里的成功圈不能充当正式 INI 圈时。训练环境里的真值只用于物理推进、奖励及独立评测。

沿用 [1.23](lesson-1.23.md) 的记法，$r_k$ 在本节的 SAC 公式里表示第 $k$ 拍的奖励。动作惩罚用归一化动作，横向与航向惩罚用本拍推进后的状态，失败标志 $d_{\mathrm{fail},k}$ 在触发失败时取 1，其余取 0。

$$
r_k=\tanh(10\Delta s_k)-8e_{y,k+1}^2-1.5e_{\psi,k+1}^2
  -0.08\tilde u_{k,1}^2-0.15\tilde u_{k,2}^2-20d_{\mathrm{fail},k}.
$$

这里 $\Delta s_k=s_{k+1}-s_k$ 是有符号前进量，单位 m。正向进度越大收益越高，边际收益逐渐减小。横向和航向项给策略一个偏好中线的先验，动作项抑制长期打满。训练没有模仿预热、预制转向器或漂移奖励。这套奖励偏向留出余量，追求最快圈速时需要检验这种偏好是否损失速度。

`sac.py` 同时训练两张 Q 网络，目标使用两张慢更新网络中较小的值。设下一拍观测为 $\mathbf{o}_{k+1}$，从当前策略采到归一化动作 $\tilde{\mathbf{u}}_{k+1}$，则

$$
y_k=r_k+(1-d_{\mathrm{fail},k})\gamma\left[
\min_i\bar{\mathcal{Q}}_i(\mathbf{o}_{k+1},\tilde{\mathbf{u}}_{k+1})
-\alpha\log\pi(\tilde{\mathbf{u}}_{k+1}\mid\mathbf{o}_{k+1})\right].
$$

两张 Q 网络最小化均方残差。策略最小化 $\mathbb{E}[\alpha\log\pi(\tilde{\mathbf{u}}\mid\mathbf{o})-\min_i\mathcal{Q}_i(\mathbf{o},\tilde{\mathbf{u}})]$。计算概率时包括 $\tanh$ 换元项。温度 $\alpha$ 自动调节，目标熵为 −3。折扣因子 0.98，目标网络每拍混入 1% 新参数。八个环境并行采样，前 500 批只收集数据。随后每批八条新交互做一次更新，均匀重采样 128 条，经验池容量 65,536。Q 网络学习率 0.0004，策略为 0.00024。

## 3　训练投入和冻结检查

[训练记录](../data/RCA2/policy/training.csv) 每 8,000 个交互步占一行。`steps` 与 `updates` 为累计数，`failures`、`episodes`、`val_steps` 为当前区间数。训练种子 2151，调参验证种子 2152。开发验证在两种训练附着系数上从十个不同位置静止起步，每次最多 1,600 拍。每次按 $5p_{\mathrm{finish}}+2p_{\mathrm{progress}}+\bar v_{\mathrm{prog}}p_{\mathrm{progress}}$ 选择是否保留新权重，其中 $p_{\mathrm{finish}}$ 是完成率，$p_{\mathrm{progress}}$ 是平均完成比例，$\bar v_{\mathrm{prog}}$ 是各次平均进度速度的均值。`selected=1` 的最后一行指向发布权重。训练后期可能退化，取最后一行会得到另一张网络。

| 阶段 | 环境交互数 | 学习更新 | 训练失败 | 仅验证交互数 | 训练循环墙钟 |
|---|---:|---:|---:|---:|---:|
| [初次试验](../data/RCA2/policy/pilot.csv) | 400,000 | 49,500 | 8,024 | 30,890 | 29.1 s |
| 主实验至发布权重，第 171 次评测 | 1,368,000 | 170,500 | 342 | 1,603,524 | 133.9 s |
| 主实验完整预算，共 180 次评测 | 1,440,000 | 179,500 | 368 | 1,675,335 | 141.5 s |

发布行已包含在主实验中，两行不可相加。还从同一初始种子独立复现了整套主实验一次，用时 150.9 s，两个权重文件与发布版逐字节一致。该次复核只检验可复现性，未将两次样本混合。墙钟来自本机 CPU 的一次运行，包括训练循环、首次编译、开发验证与保存，不含 WSL 启动和模块导入。初次试验用 48 单元隐藏层、目标熵 −2 和线性进度奖励 $10\Delta s-2e_y^2-0.5e_\psi^2-0.025\lVert\tilde{\mathbf{u}}\rVert^2-20d_{\mathrm{fail}}$，验证时限为 1,100 拍。没有一次验证跑完。随后调整奖励、网络宽度和验证时限，从随机初始化重新训练。由于同时改变了多项条件，不能把改善全部归因给某一项。

**单独检查冻结策略。** [留出结果](../data/RCA2/policy/frozen.csv)使用新起点和新噪声种子 21560–21565，沿用两种已见过的附着系数，额外加速度限幅为 ±6 m/s²。约 106.19 m 的局部 Frenet 跑道上，0.60 组成功 5/6，成功平均 37.59 s，0.75 组成功 6/6，成功平均 36.19 s。种子 21560 在 0.60 条件下约 20.17 m 处失败。该评测检查的是起点、噪声及执行器限幅变化。陌生路面的完整 INI 评测另见第二章综合实验。

## 4　在 WSL 中复现与移植

以下命令从课程仓库根目录的 WSL Bash 运行。`run.sh` 复用与课程仓库同级项目区中的工作区，默认限定 CPU 0–3，可用环境变量 `SAC_CORES` 修改。无需再次安装 Python 包。建议先跑随课权重的逐样本核对。

```bash
bash racing/lesson215/run.sh verify
bash racing/lesson215/run.sh practice --assessment --clip 6
```

第一条命令编译 [C++ 自检](../racing/lesson215/check.cpp)。[检查脚本](../racing/lesson215/verify.py)把种子 2153 生成的同一批 2,048 组物理量逐项交给三个前向实现。C++ 与 NumPy 双精度累加的最大绝对差分别约 $6.66\times10^{-16}$ rad、$1.75\times10^{-14}$ m/s²，与单精度 JAX 的差分别约 $4.76\times10^{-7}$ rad、$1.39\times10^{-5}$ m/s²。第二条命令生成 `results/lesson-2.15/frozen.csv`。

```cpp
#include "policy.hpp"  // include directory: racing/lesson215

ocl::sac::Policy policy("data/RCA2/policy/sac.txt");
// Each 40 ms tick supplies physical units and six map curvatures.
auto command = policy.step(ey, epsi, vx, actualWheel, curvature);
```

[策略文件](../data/RCA2/policy/sac.txt)包含版本、归一化、动作缩放与各层权重。加载一次后，`step` 只使用定长数组和 C++17 标准库。部署无需 Q 网络和 Python。要复现训练，则单独运行

```bash
bash racing/lesson215/run.sh train
bash racing/lesson215/run.sh verify --folder results/lesson-2.15/sac
```

输出 `sac.txt`、`critic.txt` 和 `training.csv` 均保存在 `results/lesson-2.15/sac/`。重新训练不会覆盖随课权重。

## 5　只用允许的练习记录做追加学习

```bash
bash racing/lesson215/run.sh practice --clip 6
bash racing/lesson215/run.sh adapt --input results/lesson-2.15/practice.csv --out results/lesson-2.15/adapted
bash racing/lesson215/run.sh verify --folder results/lesson-2.15/adapted
```

第一条命令产生本地格式演示。正式练习时换成来自 INI 的训练记录。每个文件记录一次连续运行，多次运行就重复传入 `--input`。每行顺序为 `s,ey,epsi,vx,wheel,k0,k1,k2,k3,k4,k5,steer,accel,ds,done`。转向和加速度填实际下发命令，碰撞转移的 `done` 为 1，正常截断为 0。最后补一行末状态，动作、进度差和标志填零。不要把下一次起步状态当作上一次的末状态。

[追加学习](../racing/lesson215/adapt.py)加载策略和 [Q 网络快照](../data/RCA2/policy/critic.txt)，保留目标网络和温度，重置 Adam 优化器的一阶与二阶矩估计。只用允许的新增记录均匀抽样，重算奖励中的横向和航向项时使用记录中的估计值。每八条新交互约更新一次，最少一次、最多 160 次，学习率取原来的十分之一。全程没有调用仿真器额外收集数据。`adaptation.csv` 给出交互、失败、更新、耗时和动作变化。一次 906 拍的本地演示触发 113 次更新，转向与加速度输出的变化 RMS 分别约 0.0090 rad、0.477 m/s²。动作发生变化仅说明更新生效，是否更快或更稳需要重新冻结并闭环评测。
