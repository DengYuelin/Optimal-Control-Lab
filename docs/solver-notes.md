# 车辆有限时域求解器的实现笔记

[MATLAB 主循环](../+lab/+racing/opt_solve.m) · [符号约定](notation.md) · [单步预测](../+lab/+racing/opt_step.m) · [C++ 优化器](../racing/advanced/solver.hpp) · [部署包装](../racing/advanced/controller.hpp)

> 本手册对应 [2.7](lesson-2.7.md)、[2.8](lesson-2.8.md)、[2.11](lesson-2.11.md) 与 [2.13](lesson-2.13.md)–[2.16](lesson-2.16.md) 的车辆求解器。实验目录保留原编号，见[新旧编号对照](experiment-index.md)。

## 一个不用启动仿真器的检查

取 S 弯里程 29.25 m 处的一组固定输入，先从全零动作序列求解。下面 15 拍覆盖 0.60 s。两组使用同样的初态和代价。

```matlab
folder = fullfile('data','RCA2','advanced');
if ~isfile(fullfile(folder,'section.csv')), folder = 'results/advanced'; end
route = readmatrix(fullfile(folder,'section.csv'));
x = [29.25 .04 -.035 2.7 .065];
seed = zeros(15,2);
cfg = struct('iterations',2);
[U,info,K,X] = lab.racing.opt_solve(route,x,seed,cfg);
cfg.linear = true;
[Ulinear,local] = lab.racing.opt_solve(route,x,seed,cfg);
disp([U(1,:);Ulinear(1,:)])
disp([info.before info.after; local.before local.after])
```

非线性搜索第一拍约为 $[0.1507,\ 0.2712]^\top$，线性近似约为 $[0.1427,\ 0.2196]^\top$。两条预测轨迹上的代价分别约为 27.90 和 58.06。这里同时改变了模型推进方式和迭代次数，不能由这些数值单独推断 INI 上的控制优劣。

## 先核对接口

单拍状态 $\mathbf{x}=[s,e_y,e_\psi,v_x,\delta]^\top$，控制 $\mathbf{u}=[\delta_{\mathrm{cmd}},a_{\mathrm{cmd}}]^\top$。$e_y,e_\psi$ 在局部弯道相对给定中线、在整圈相对地图基线定义，左偏、逆时针为正。$\delta$ 是实际轮角，$\delta_{\mathrm{cmd}}$ 是目标轮角。预测窗口有 $N=H+1$ 个状态和 $H$ 条动作，地图有 $M$ 行。MATLAB 接口将每个列向量转置为一行，预测偏移 $i=0$ 对应第 1 行。

| 变量 | 形状 | 列顺序与单位 |
|---|---|---|
| `route` | $M\times 11$ | 里程、地图 x 和 y（m），切线航向（rad），曲率（1/m），左、右余宽（m），参考线的横向偏移（m）、相对航向（rad）、目标速度（m/s）、参考轮角（rad） |
| `x` | $1\times 5$ | 里程 $s$、横向位置 $e_y$、相对航向 $e_\psi$、纵向速度 $v_x$、实际轮角 $\delta$ |
| `U` | $H\times 2$ | 目标轮角（rad）、加速度（m/s²）。初值和输出形状相同 |
| `X` | $(H+1)\times 5$ | 含初态和终态的预测序列 |
| `K` | $2\times5\times H$ | 已经包含负号的局部反馈增益，`U(k,:).' + K(:,:,k)*(xhat-X(k,:)).'` |

实际定位先在局部窗口投影到地图。`x` 中的里程沿地图正向计量，跨圈保持连续，倒车时可以减小，闭环地图仅查表时折回起点。采用 `loop=true` 时，路线表的首行里程是 0，末行的位置重复首行、里程等于圈长。生成地图的 `lap_map` 输出则不重复首点。

每个周期是 40 ms。预测器用 4 个 10 ms 步推进舵机，取这 4 步更新前的预测实际轮角均值进入运动学转向公式，加入纵向阻力近似。`opt_step` 接收一行或多行已配对的状态和动作，可以直接检查无噪声单步预测。外部仿真器独立计算赛车运动。

## 一轮迭代做什么？

1. **前推。** 给定输入序列，从当前估计状态滚出名义轨迹。转向指令限制在 $[-0.466,0.434]$ rad，加速度限制在 $[-6,6]$ m/s²。
2. **局部近似。** 对每个时间步的状态转移和代价残差用中心差分求雅可比。若残差为 $\mathbf{e}$，其雅可比为 $J_e$，局部代价为 $\tfrac12\mathbf{e}^\top\mathbf{e}$，则梯度为 $J_e^\top\mathbf{e}$，Gauss–Newton 曲率为 $J_e^\top J_e$。
3. **反向递推。** 局部状态转移雅可比为 $F_k=[A_k\ B_k]$，下一拍价值函数的梯度和曲率为 $\mathbf{p}_{k+1},P_{k+1}$。将 $F_k^\top\mathbf{p}_{k+1}$ 和 $F_k^\top P_{k+1} F_k$ 加入当前局部问题。两个输入有上下界，枚举无约束解与四条边上的最小值。触限输入的局部反馈行设为零，另外的输入仍可调节。
4. **前向搜索。** 尝试步长 $1,1/2,\ldots,1/16$，叠加局部反馈，再投影到输入限幅。接受第一条能降低当前代价的序列。返回轨迹反馈时，沿最后接受的轨迹重新反推增益。

输入使用硬限幅。轮胎附着近似、道路边界和历史终端管道使用软惩罚，不能从求解器返回正常推断轨迹安全。`info.violation` 只计算预测的最大道路边界松弛量，实际完赛和碰撞以外部评测器为准。

## 改变决策时机、模型和终端代价

| 选项或调用方式 | 作用 |
|---|---|
| `iterations` | 最多执行多少轮反推和前向搜索，默认 3 |
| 离线策略 | 一次求出较长的 `U,K,X`，在线按估计里程插值并反馈。圈内不再求解 |
| 滚动优化 | 每拍用新的状态估计重新求解，只执行第一条指令。可以把上次解左移一拍作为初值 |
| `linear=true` | 仅执行一次局部求解，候选轨迹使用线性化转移推进。默认在搜索中使用非线性转移 |
| `noise` | 输入乘性噪声的相对标准差。观测噪声由定位黑盒独立给出 |
| `contour=true` | 奖励前进里程，速度超目标上限才受罚。`free_line=true` 时减小贴线权重，允许自主选择走线 |
| `basis`、`inv` | 冻结 GP 的字典和逆协方差。`robust=true` 时依据当前初态和初始指令的后验标准差在本次预测内统一加宽边界余量 |
| `memory` | 一圈成功历史的 $[s,e_y,e_\psi,v_x,\delta,\text{剩余秒数}]$ 表。仅在竞速模式下更换终端项 |

记 $B_k$ 的第 $c$ 列为 $\mathbf{b}_{k,c}$。输入通道 $c$ 的乘性噪声给下一拍状态带来的扰动为 $\sigma_u\mathbf{b}_{k,c}u_{k,c}\xi_{k,c}$。若各 $\xi_{k,c}$ 相互独立，均值为零、方差为 1，则该通道对期望局部未来代价的贡献为 $\tfrac12\sigma_u^2 u_{k,c}^2\mathbf{b}_{k,c}^\top P_{k+1}\mathbf{b}_{k,c}$。实现中负的数值曲率截到零。这一项在每轮反推时更新，前向搜索时固定。因此 `noise>0` 时，请在同一轮迭代内比较代价，跨迭代的 `before` 和 `after` 中噪声项的权重可能变化。

GP 字典的前三列是训练输入 $[\hat v_x/1.3,\ \hat\delta/0.18,\ a_{\mathrm{sent}}/3]$ 的分组均值，后两列为航向误差变化率、纵向加速度的后验权重。预测时用当前预测状态和候选指令查询，第一项加到预测横摆角速度，详见 [2.15](lesson-2.15.md)。同一份预测修正可以用于离线策略和逐拍求解。

## Frenet 轮廓控制与历史终端代价

车身沿道路切线前进的速度决定预测进度，$\dot s=v_x\cos e_\psi/\max(0.35,1-\kappa e_y)$。这个简化的 MPCC 直接使用法向投影和里程，没有另设虚拟进度控制量。不使用历史时，终端项为 $-24s_H$。相同起点下，这与奖励预测窗口内的前进距离等价。固定线和自由线分别在偏离参考超过 0.07 m 和 0.49 m 后另加二次罚。固定线也允许少量偏差。投影依赖局部路径，偏离参考线太远或弯道交叉时要另查匹配是否正确。

使用成功圈后，设圈长为 $L_{\mathrm{lap}}$、历史总用时为 $T_{\mathrm{lap}}$。终端进度项改为 $(24L_{\mathrm{lap}}/T_{\mathrm{lap}})\,\tau^{\mathrm{hist}}(s_H)$，跨线时按圈数扣除对应时间，避免接缝处凭空增加一圈代价。按里程插值得到参考终端状态，相对历史的横向位置、航向、速度和轮角允许偏离 $[0.08\ \text{m},0.06\ \text{rad},0.25\ \text{m/s},0.06\ \text{rad}]$。超出部分再加二次罚。这个松弛实现不保证递归可行，改变附着后也需重新检查历史圈的有效性。

## 复算移植对照

用 [opt_export](../+lab/+racing/opt_export.m) 读取已经生成的 `section.csv`，生成七组相同初态、相同 15 拍初值的参考动作。再由 [validate.py](../racing/advanced/validate.py) 核对 C++ 输出。这里的两点 GP 与四行历史特意固定，便于独立复算各条代码分支。真实赛道上的学习效果要看另外采集的训练圈和留出圈。

```matlab
lab.racing.opt_export('results/advanced')
runtests('tests/TestRaceOptimizer.m')
```
