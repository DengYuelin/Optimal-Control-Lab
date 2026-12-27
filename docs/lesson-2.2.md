# 2.2　逐拍移植到 C++

[课程目录](curriculum.md#s2-2) · [符号约定](notation.md) · [上一节　把循迹写成控制问题](lesson-2.1.md) · [MATLAB 入口](../chapter2_02.m) · [复现指南](racing-run.md) · [下一节　命令什么时候生效？](lesson-2.3.md)

**同样的程序逻辑，换一种语言后，怎样把实现错误与车辆响应分开？** 先固定输入历史，再让每辆车按自己的反馈走。换车之前不动参数。

```matlab
[r,fig] = chapter2_02();                % 读取随课 WSL 结果，重新计算 MATLAB 基准
disp(r.port)                            % 同一拍输入，逐列最大绝对差值
disp(r.summary)                         % 各自闭环，按共同经过的里程评分
lab.racing.replay(r,'on','',0.72)       % 看高速组此刻的请求与实际轮角
```

## 移植到 C++ 后，如何知道控制器没有变？

先把每拍信号分为两组。CSV 的前五列给时间、质心位置、航向和纵向速度。时间只用于检查节拍，C++ 从其余四项和本次的目标速度独立算出指令。`samples-*.csv` 后五列是验算答案，分别为弧长、横向偏差、航向误差、目标转角和加速度。

| 要核对的行为 | MATLAB | C++ |
|---|---|---|
| 质心换算到后轴、在上次匹配附近查找线段、左偏为正 | [rollout](../+lab/+racing/rollout.m) 与 [project](../+lab/+racing/project.m) | [Controller::project](../racing/lesson21/controller.cpp) |
| 首拍微分为零、条件积分、左右不对称限幅 | [controller](../+lab/+racing/controller.m) | [Controller::step](../racing/lesson21/controller.cpp) |
| 重开时清空两个积分、上一拍偏差和路径进度 | 每次 rollout 重新初始化 | [Controller::reset](../racing/lesson21/controller.hpp) |

[导出函数](../+lab/+racing/export_case.m)把有向中线、初态、车身参数、增益和节拍写入一份配置。C++ 在初始化时预计算线段，每拍不分配内存。独立的 [C++ 检查](../racing/lesson21/check.cpp)覆盖符号、首拍、重置、限幅、积分恢复和无效输入。随后 [Python](../racing/lesson21/experiment.py) 通过 [nanobind](../racing/lesson21/binding.cpp) 调用同一份 C++ 模块，按时间顺序回放两份 MATLAB CSV。

| 目标速度 | 回放拍数 | 最大横向偏差差值 | 最大转角指令差值 | 最大加速度指令差值 |
|---|---:|---:|---:|---:|
| 1.2 m/s | 418 | 4.79 × 10⁻¹⁴ m | 4.39 × 10⁻¹² rad | 2.58 × 10⁻¹⁴ m/s² |
| 2.4 m/s | 212 | 4.74 × 10⁻¹⁴ m | 3.77 × 10⁻¹² rad | 2.66 × 10⁻¹⁴ m/s² |

五项输出均满足绝对误差不超过 $10^{-6}$。同样输入下两种实现给出一致的动作。换成实时观测后，一次很小的车辆响应差异就会改变下一拍的输入，因此不能再要求两辆车逐拍给出相同指令。

**输出相同，记忆也相同吗？** 饱和时，两个不同的积分值可能都给出同一个限幅转角。每拍更新后再读回横向积分、速度积分与下一拍要用的历史误差。第 $k$ 拍读回的 `previous` 存的是 $e_{\mathrm{PID},k}=-e_{y,k}$。到第 $k+1$ 拍，它才是上一拍误差。MATLAB [重建记忆](../+lab/+racing/pid_memory.m)，C++ 从控制器实例取值。`memory-*.csv` 只给验算程序，控制器不能从中恢复状态。对照 [418 拍](../data/RCA2/port-1.2.csv)和 [212 拍](../data/RCA2/port-2.4.csv)，三个记忆量的最大绝对差均小于 $10^{-12}$。再注入 NaN 和无穷值，验证拒收后记忆不变，重置后首拍可重复。

## 把控制权交给 C++，再换车

用 F1Tenth-INI 的 `Simulator` 加载 RCA2 碰撞地图和 `sim1`，采用 JAX 的 `ODE:ks_pacejka` 混合模型。每 40 ms 从仿真车读取一次状态，C++ 同时控制转向和加速度，保持四个物理步。每 10 ms 单独记录真实前轮角和后轴轨迹。关闭车模内部速度环，不经过 Pure Pursuit、预制速度表或附加通信延迟。

![左列低速，右列提速。蓝色为运动学模型，橙色为 INI。下排用相同时间轴比较目标和实际轮角。](lesson-2.2-results.png)

| 目标速度 | MATLAB 到达 44 m | INI 首次碰墙时间 | 碰墙时的 s | INI 全程最大绝对偏差 | INI 全程指令饱和 |
|---|---:|---:|---:|---:|---:|
| 1.2 m/s | 16.71 s | 17.93 s | 39.47 m | 80.92 cm | 259 / 449 拍 |
| 2.4 m/s | 8.47 s | 2.80 s | 27.95 m | 84.93 cm | 48 / 70 拍 |

两次碰墙均立即停止，未重生、未补跑、未重新整定。表中 INI 时间为距起步的碰墙时间，不能当作完赛用时。将 519 拍 INI 实测观测反向送进 MATLAB，重新算出的两路指令也都满足同一容差。用车身矩形和占用地图独立检查，首次接触时间与 INI 一致。

### 怎样公平比较一次没有跑完的实验？

用两车都经过的中线位置，每隔 0.1 m 取样。车在弯内可能短暂退回，按时间顺序对每个位置的**首次通过**插值。碰墙后不外推，也不将空白区间填零。

| 目标车速 | 共同比较区间 | MATLAB / INI 实速均值 | MATLAB / INI 横向 RMS |
|---|---|---|---|
| 1.2 m/s | 28.0–39.5 m，部分计分段 | 1.21 / 1.16 m/s | 0.94 / 36.08 cm |
| 2.4 m/s | 24.0–27.9 m，仅起步段 | 2.28 / 2.03 m/s | 0.22 / 31.00 cm |

低速组的进度一度达到 39.56 m，再退回 39.47 m。高速组在 28 m 前就碰墙，**正式计分段没有可比数据**。只能在同一行内比较两车，不能据此推断高速比低速误差小。

### 在 0.72 秒按暂停

高速 INI 组此时的后轴只向左偏了约 1.44 cm，车速为 2.14 m/s。C++ 已要求右打到 −0.466 rad，实际前轮角是 −0.184 rad。下一拍目标仍为 −0.466 rad，实际轮角到达 −0.312 rad。40 ms 内轮角改变了约 0.128 rad，正好接近 `sim1` 的 3.2 rad/s 转向速率上限。

比较同一拍的指令和轮角时，观测先于新指令生效。看下一拍才能判断车轮响应了多少。运动学推演允许瞬时打轮，INI 还包含转向伺服、阻力和轮胎响应。当前证据能说明车轮跟不上部分指令，不能把碰墙单独归因于转向限速。**2.3 的第一个验证实验**是在 MATLAB 中保持其余条件，单独加入转向限速，再检查摆动开始位置和增长速度。

## 从源码复现实验

**1　从 MATLAB 导出。** 在仓库根目录运行以下命令。该命令重建 `results/lesson-2.1/` 下的配置和参考 CSV，不修改 `data/RCA2/` 里的课堂记录。

```matlab
lab.racing.export_case()
```

**2　从 Windows 调用 WSL。** 以下命令在仓库根目录的 PowerShell 中运行。使用已安装的 `Optimal-Control-Lab-Workspace` 和 Ubuntu 24.04。默认目录结构见[工作区说明](roadmap.md)。如在 WSL 的其他位置安装，先将 `OCL_WS` 指向包含 `handoff/env.sh` 的工作区。环境脚本应提供 `F1_ROOT`、`PYTHON` 和上游 Python 搜索路径。

```powershell
wsl.exe -d Ubuntu-24.04 --exec bash racing/lesson21/run.sh replay
wsl.exe -d Ubuntu-24.04 --exec bash racing/lesson21/run.sh compare
```

[运行脚本](../racing/lesson21/run.sh)用 CMake、Ninja、C++17 和 nanobind 构建。第一行单独验证 C++ 与 MATLAB。第二行也会先做同样的检查，超差立即停止，全部通过后才启动 INI。只想复现实验时直接运行第二行即可。INI 使用无界面模式，碰墙是实验结果，脚本成功表示数据已生成。检查输出的 `finished`、`contact` 或 `timeout` 判断车辆是否通过。

**3　检查本次运行。** 切回 MATLAB，显式指定新生成的文件夹。省略文件夹时读取仓库随附的记录。

```matlab
out = fullfile('results','lesson-2.1');
[r,fig] = chapter2_02('on',out);
disp(r.port)
disp(r.summary)
lab.racing.replay(r,'on','',0.72)    % 查看高速组首次指令饱和
lab.racing.replay(r)                   % 动画回放
lab.racing.replay(r,'off',fullfile(out,'INI-PID.mp4'))  % 可选视频
```

`replay.json` 给出逐列最大差值。两份 `ini-*.csv` 每行对应 10 ms 的物理状态。转角与加速度指令在接下来的一步施加，终止行不再产生指令。[compare_ini.m](../+lab/+racing/compare_ini.m)重新计算观测到指令的映射并检查每一拍，再生成对照图。

---

原始实验记录与复现步骤　[原实验 2.1](experiment-2.1.md)
