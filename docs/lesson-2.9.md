# 2.9　求解器怎么部署？

[课程目录](curriculum.md#s2-9) · [符号约定](notation.md) · [上一节　预测满足边界吗？](lesson-2.8.md) · [MATLAB 入口](../chapter2_09.m) · [复现指南](racing-run.md) · [下一节　把采样放进同一预算](lesson-2.10.md)

如果一拍有 40 ms，但状态估计在第 35 ms 才到，控制器真正能等的只有 5 ms。哪些计算可以利用上一拍的计划提前做？先让同一份模型从 MATLAB 的一行导数走到 C++ 的第一条指令，再拆开计时。

```matlab
[r,fig] = chapter2_09();
disp(max(r.derivatives{:,["matlab" "difference" "generated"]}))
disp(r.maxError)      % 两列分别为转角请求误差 (rad)、加速度请求误差 (m/s²) 的绝对峰值
disp(r.summary(:,["mode" "seed" "meanPrep" "meanFeedback" "meanTotal" "p95"]))
lab.racing.replay_benchmark(r.pair)
```

![手写导数和自动微分的差、逐拍指令差、准备及反馈耗时、控制周期内的总耗时](lesson-2.9-results.png)

## 1　先查单位与导数，再看轨迹

从 1.6 的局部线性化开始。2.8 的 $F(\mathbf{x},\mathbf{u};\kappa)$ 有五个输出，按 $s,e_y,e_\psi,v_x,\delta,\delta_{\mathrm{cmd}},a_{\mathrm{cmd}}$ 排列输入，固定该步曲率，导数 $[A\ B]$ 是 $5\times7$ 矩阵。

以最容易移植错的舵机为例。一次控制请求内有四个 10 ms 子步，轮角每步更新为

$$
\delta^+ = \delta+\operatorname{clip}\big(0.2121(\delta_{\mathrm{cmd}}-\delta),-0.032,0.032\big).
$$

每个子步先取轮角加入平均值，再更新。未触发速率限制时，$d\delta^+=0.7879\,d\delta+0.2121\,d\delta_{\mathrm{cmd}}$。达到饱和且远离切换点时，$d\delta^+=d\delta$。把四步导数串起来，才能得到平均轮角对当前指令的响应。只在控制周期末取一次轮角会同时改变模型和导数。

[MATLAB 手算](../+lab/+racing/solvers_jacobian.m)和[自动微分生成器](../racing/solvers/generate.py)独立写出相同规则。[校验脚本](../racing/solvers/check.py)还直接扰动[原 C++ 模型](../racing/advanced/model.hpp)，做步长 $10^{-6}$ 的中心差分。128 组测试逐元素比较，MATLAB 与生成的 C 导数最大相差 $1.67\times10^{-16}$，中心差分最大相差约 $3.43\times10^{-9}$。图 A、B 为便于对数显示，把极小值画在 $10^{-18}$。在截断或绝对值的折点上，左右导数可能不同，不能将上述精度外推到折点。

## 2　从符号模型生成可链接的 C 函数

本例选用 **CasADi 3.7.2 + QRQP**。16 拍共 32 个控制变量，消去状态后直接解稠密小型 QP。这样能在一份实现里检查矩阵、局部最优性残差和首拍输出。acados 仍可作为更长时域的替代方案，本实验未使用或比较它。

| 文件或入口 | 工作 |
|---|---|
| [generate.py](../racing/solvers/generate.py) | 将离散推进 `transition`、带导数推进 `sensitivity` 和有源集 QP 求解器 `direction` 生成到 `vehicle.c/.h` |
| [CMakeLists.txt](../racing/solvers/CMakeLists.txt) | 把生成的 C 与 C++17 控制器编译进同一个 `ocl_solvers` 模块 |
| [solver.cpp](../racing/solvers/solver.cpp) | 管理热启动、局部 QP、非线性回代、输入限幅和拒发。生成代码负责求解内层 QP，SQP 外循环由 C++ 实现 |
| [race.py](../racing/solvers/race.py) | 驱动 INI，提供带噪观测、计时与记录。仿真真值只用于构造观测和评分 |

## 3　把一次 SQP 拆到观测两侧

沿用 2.8 的局部预测偏移。上一拍的估计状态和已接受命令通过模型前推一步，给出本拍的先验初态 $\bar{\mathbf{x}}_0$。沿移位计划线性化后，第 $i$ 步的偏移可以写成

$$
\Delta\mathbf{x}_i=\Phi_i(\hat{\mathbf{x}}_k-\bar{\mathbf{x}}_0)+S_i\Delta\mathbf{U}.
$$

$S_i$ 描述整串动作增量怎样影响该步状态。$\Phi_i$ 是前面各步状态雅可比的连乘。收到新观测后，只要更新括号里的初值误差，就能修正线性项和走廊上下界。

| 阶段 | 多轮 SQP | 实时迭代 RTI |
|---|---|---|
| `prepare`，尚未收到本拍观测 | 从先验展开热启动，冻结参考与曲率 | 同样展开，并预先计算雅可比、$S_i$、Hessian 和约束矩阵 |
| `command`，收到 $\hat{\mathbf{x}}_k$ 后 | 以新估计为初态建立局部问题，最多解 10 次 QP | 修正初值偏差，最多解一次预备好的 QP |
| 输出前 | 两种方法都检查 QP 残差，按 $1,1/2,\ldots,1/16$ 回溯，再用非线性模型检查计划 | 同左 |

`stationary` 表示动作改变量的最大绝对值小于 $10^{-4}$。`no_descent`、`limit` 和 `qp_rejected` 分别代表没有可接受步、达到外循环上限和局部解未通过检查。它们都需要再检查保留的计划。`rejected` 则记录最终计划是否因越界而被拒绝。把“迭代提前结束”和“本拍没发优化动作”混在一起，会误判部署故障。

## 4　同一包输入是否得到同一条命令？

仿照 2.2，先锁住输入再比较实现。[参考程序](../racing/solvers/replay.py)用 NumPy 重新组装压缩后的矩阵，调用同一个 CasADi QP 的解释执行版本。每拍使用 C++ 收到的先验、观测、初值和道路预览，比较首条请求，包含求解失败后的分支。种子 2901–2903 共 [607 拍](../data/RCA2/solvers/packets.csv)，转向最大差 $8.27\times10^{-14}$ rad，加速度最大差 $3.73\times10^{-14}$ m/s²。图 B 按通道分别画出绝对差。两项单位不同，不能合为一个有物理单位的误差。旧日志的 `error` 仅保留作数值排查。这项校验覆盖组装和部署差异，双方共有的模型偏差仍要用闭环发现。

在 2.8 的连续弯上将走廊半宽设为 0.24 m。下表对三个种子各自的均值再求平均。时间从 Python 调用开始量到 C++ 返回，包含语言绑定，未计入观测生成、计划移位、日志和仿真步进。

| 方法 | 准备 | 收到观测后 | 两段相加 | 横向 RMS |
|---|---:|---:|---:|---:|
| 多轮 SQP | 13.07 μs | 1242.47 μs | 1255.54 μs | 6.39 cm |
| RTI | 26.54 μs | 196.97 μs | 223.51 μs | 7.08 cm |

RTI 多花约 13 μs 做准备，平均反馈等待缩短约 1 ms，代价是较少的修正机会。这也包含少做迭代的收益，不能全部归功于提前准备。这里按两段相加检查 40 ms 预算，没有人为注入开头假设的 35 ms 等待。

<a id="rebuild"></a>
## 5　从 WSL 重新生成、编译与测量

仅查看图表时，MATLAB 直接读取[仓库记录](../data/RCA2/solvers/)。若需重跑，从已配置好 F1Tenth-INI 的 WSL Ubuntu 仓库根目录执行。脚本默认查找 `../../Optimal-Control-Lab-Workspace/handoff/env.sh`，也可设置环境变量 `OCL_WS` 指向工作区。

```bash
bash racing/advanced/run.sh build     # 首次构建共同使用的道路接口
bash racing/solvers/run.sh install    # 仅首次需要联网，独立安装 CasADi
bash racing/solvers/run.sh            # 生成、编译、检查、17 组闭环和逐拍回放
```

依赖和生成代码在工作区的 `controllers/solvers/deps` 和 `controllers/solvers/build`。单独用 `bash racing/solvers/run.sh build` 可在编译、单步测试后停止。完整结果写入仓库的 `results/solvers`，保留所有种子的详细日志。按 `chapter2_09('on','results/solvers')` 查看本机测量。计时随机器负载而变，先检查导数、首条动作与状态码，再解释速度差异。
