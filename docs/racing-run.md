# 赛车实验复现　从 MATLAB 回放到 C++ 驾驶与传感器采集

[课程目录](curriculum.md) · [符号约定](notation.md) · [求解器笔记](solver-notes.md) · [赛线与速度规划](planning-notes.md) · [SAC 训练与部署](sac-notes.md)

## 按新版教材开始

在 MATLAB 将当前目录切到含 `run_lab.m` 的仓库根目录。使用字符串节号，一次选同一章里的若干节。可查[第二章 20 个入口](experiment-index.md#additions)和[第三章 26 节](experiment-index.md#sensing)。只跑讲义时用随课记录，需要[重采事故观测](#sensing)、[重跑定位闭环](#localization)、[从零开始跑首圈](#explore)、[重跑赛线与静态绕行](#planning)、[更换 INI 自车](#traffic)或[冷启动验收](#mission)再启动 WSL。

```matlab
r = chapter2_02(); disp(r.port)                  % 同输入与各自闭环
lab.racing.replay(r,'on','',0.72)
s = chapter2_03(); disp(s.exchange)              % 接口时钟
a = chapter2_20(); disp(a.factors)               % 撞墙前后
lab.racing.replay_benchmark(a.pair,'on','',17)
book = run_lab(["2.9" "2.10"],"results/comparison");
disp(book{10}.summary)
```

`chapter2_XX` 使用随课日志和本机 MATLAB 计算。改 C++ 后，请在[准备好的 WSL 环境](#setup)重跑对应实验，在 MATLAB 用第二个参数指定新数据文件夹。默认调用仍然读随课数据。只有重建占用图骨架需要 Image Processing Toolbox，2.13 也可读取已提取的地图。

| 教材 | WSL 操作 | 读回说明 |
|---|---|---|
| 2.1–2.7 | [原实验 2.1–2.5](#early) 与 [2.6](#advanced)。2.2 做 `compare`，2.3 另跑 `exchange` | [2.3](lesson-2.3.md) 的第 2、3 个参数分开选时序数据和接口交换数据 |
| 2.8–2.10 | `bash racing/solvers/run.sh` | `chapter2_09('on','results/solvers')`，另两节共用该目录 |
| 2.11、2.12、2.18 | `bash racing/guard/run.sh` | `chapter2_12('on','results/guard')`。单测有界残差执行 `bash racing/guard/run.sh residual`。重拟合速度策略见 [2.18](lesson-2.18.md) |
| 2.13–2.16 | [原实验 2.9–2.14](#advanced) | `chapter2_16('on','results/advanced')` |
| 2.17、2.19、2.20 | `bash racing/acceptance/run.sh all` | `chapter2_20('on','results/acceptance')`。2.19 第三个参数可另选原九种方法的整圈记录 |

新实验均从仓库根目录在 WSL 中运行。初次准备下面三个模块时，先执行编译步骤。CasADi 3.7.2 只装入工作区的 `controllers/solvers/deps`，首次安装需能访问软件源。生成的 C 代码、运行环境、缓存和构建产物都留在工作区。

```bash
bash racing/advanced/run.sh build
bash racing/solvers/run.sh install     # 首次需要，已有可跳过
bash racing/solvers/run.sh build
bash racing/guard/run.sh build
```

完整 `all` 会重训三组 SAC。单独复测回归用 `bash racing/acceptance/run.sh regression`，各阶段的输入与输出见 [2.17](lesson-2.17.md)、[2.19](lesson-2.19.md)、[2.20](lesson-2.20.md)。计算耗时因硬件和负载而变，不能把随课记录里的最慢一拍当成本机的上界。

<a id="sensing"></a>

## 第三章　重采 2.20 碰墙前的传感器数据

[3.1](lesson-3.1.md) 用 [2.20 的碰墙记录](../data/RCA2/acceptance/case_hit.csv)核对 40 ms 一次的决策。旧表没有每个 10 ms 物理步的 IMU、轮速和激光扫描，插值无法还原这些观测。3.2 和 3.4–3.9 可直接读[随课数据](../data/RCA2/sensing/)。需要重采时，在[准备好的 WSL Ubuntu 24.04](#setup) 中从仓库根目录运行以下命令。

```bash
bash racing/advanced/run.sh build    # 已编译本版绑定可跳过
bash racing/sensing/run.sh
```

[启动脚本](../racing/sensing/run.sh)加载工作区的 `handoff/env.sh`。默认在 RCA2 赛道用 sim1 赛车、JAX Pacejka 动力学和 C++ 策略的[随课权重](../data/RCA2/policy/sac.txt)重跑 [incident 场景](../data/RCA2/acceptance/factors.csv)。[采集器](../racing/sensing/record.py)复用 [2.20 的闭环](../racing/acceptance/drive.py)，先记录逐步状态及下发指令，再按 INI 的 `run/run_simulation.py` 调用 `IMUSimulator.from_states`、`MotorSensorSimulator.from_states` 和 `LidarSimulator.from_env_state` 生成观测。新观测不参与原策略决策。四张表写入 `results/sensing/`，时间 `t` 均为仿真秒数。

| 随课表 | 采样 | 字段与用途 |
|---|---|---|
| [observations.csv](../data/RCA2/sensing/observations.csv) | 0–17.40 s，每 10 ms 一行 | `omegaRear` 为纵向车速除以轮半径 0.030876 m 得到的后轮角速度。`gyroZ` 为横摆角速度，两者单位均为 rad/s。`ax,ay` 为后轴前方 0.15 m 处的 IMU 加速度（m/s²）。`deltaApplied` 是本时刻起送给舵机的轮角目标（rad），末行无新指令，记为 NaN。 |
| [truth.csv](../data/RCA2/sensing/truth.csv) | 同上，共 1,741 行 | `xR,yR,psi` 为后轴位姿（m、m、rad），`vx,vy` 为质心在车体系的速度（m/s），`delta` 为实际轮角（rad）。用于外参对照和独立评分。 |
| [scans.csv](../data/RCA2/sensing/scans.csv) | 15.80–17.36 s，每 40 ms 一帧 | `angle,range` 为标称光束角（rad）和距离（m）。首帧以种子 12345 初始化测距噪声，标准差为 0.01 m。每帧 1,080 束从第 1 束起每 10 束取一束，共 40 × 108 行。激光原点在质心前 0.27 m，换算到后轴前方为 0.39137 m。 |
| [lap-scans.csv](../data/RCA2/sensing/lap-scans.csv) | 0–17.40 s，每 40 ms 一帧 | 沿用同一组标称角，从零时刻起使用独立种子 3801，一共 436 × 108 束。记录到碰墙为止，未跑完整圈。与短窗口的测距噪声不同。 |

**核对重采。** 增加全程扫描后，复跑仍在 17.40 s 碰墙，原有三张表与 3.1–3.4 的随课文件逐字节一致。将 `truth.csv` 的后轴位置换回质心，与旧表对齐 436 个时刻。质心横坐标、纵坐标和航向的最大绝对差分别约为 5.01 × 10⁻⁹ m、5.02 × 10⁻¹⁰ m 和 5.00 × 10⁻¹⁰ rad，符合两次导出时的舍入精度。采集器另核对 435 拍下发指令各保持四步。要用新数据重算激光对照与航位推算，在 MATLAB 运行 `chapter3_02('on','results/sensing')` 和 `chapter3_04('on','results/sensing')`。

[3.5](lesson-3.5.md) 和 [3.6](lesson-3.6.md) 在 MATLAB 中用补采数据叠加标定误差、位姿噪声、延迟和跳变。[3.7](lesson-3.7.md) 根据同一段运动模拟第二枚 IMU。三节使用固定随机种子，各自的观测条件见讲义。要用新扫描复算 [3.8](lesson-3.8.md)，运行 `chapter3_08('on','results/sensing')`。

<a id="localization"></a>

## 第三章　把定位估计送回 2.6 的 C++ 控制器

[3.9](lesson-3.9.md) 有两组实验。上面的事故重采用于六段定位回放。跟踪实验单独重跑 2.6，在同一已知起点比较四组观测。随课 [localization.csv](../data/RCA2/sensing/localization.csv) 提供四次真实的仿真闭环，MATLAB 可独立读取。

先在 MATLAB 仓库根目录生成 [2.6 的控制参数与逐拍移植样例](../+lab/+racing/export_noise.m)。本地输出目录保留原实验编号 `results/lesson-2.5`。

```matlab
lab.racing.export_noise()
```

再在 WSL 的仓库根目录运行。若已按上一节重采过事故记录，可跳过第一行。

```bash
bash racing/sensing/run.sh
bash racing/sensing/localization.sh
```

[启动脚本](../racing/sensing/localization.sh) 复用第二章的编译目录与 C++ 绑定，先跑两项 CTest，再重放七套 MATLAB 样例。[仿真程序](../racing/sensing/localization.py) 沿用 sim1、JAX Pacejka、附着系数 0.75 和 2.6 的前馈与反馈增益，固定 2.4 m/s。定位器在 Python 中运行，C++ 仍只接收原来的五个观测量。仿真按固定周期推进，未模拟粒子计算耗时或额外执行延迟。

输出写入 `results/sensing/localization.csv`。沿用 2.6 的字段，增加 `scan` 表示该拍是否用激光校正。四组依次为真值对照、纯里程计、5 Hz 校正与 25 Hz 校正。三组估计都用模拟电机轮速、带固定偏置的陀螺和舵机模型。两组粒子滤波使用相同随机种子 3901，激光始终按 25 Hz 生成，5 Hz 组每五帧使用一帧。每次闭环得到的轨迹可能不同。

```matlab
r = chapter3_09('on','results/sensing');
disp(r.tracking)
% 只核对新闭环时不需要重采事故
[summary,runs] = lab.racing.localization_runs('results/sensing');
disp(summary(:,["mode","ticks","scans","poseCm","trueCm","maxDiff"]))
```

检查末行没有新命令、扫描频率符合预期、每个 C++ 输出都能用同一拍的估计包在 MATLAB 复现。评分只使用独立计算的真实后轴投影。默认调用 `chapter3_09()` 仍读随课记录。

<a id="explore"></a>

## 第三章　无图驾驶与首圈建图

[3.10](lesson-3.10.md) 用 2.20 的事故扫描观察局部通道。[3.11](lesson-3.11.md) 重新发车，司机只有激光量程、轮速折算的车速和上一拍指令。想先看结果，在 MATLAB 运行 `lap = run_lab("3." + string(10:14));` 即可。默认读取[随课首圈记录](../data/RCA2/explore/)，无需 WSL。

要改选弧或限速，编辑 [driver.cpp](../racing/explore/driver.cpp) 中的 `explore`，再在[准备好的 WSL 环境](#setup)中从仓库根目录运行。第二章的仿真绑定已编译时，可跳过第一行。这组实验不依赖 SAC 训练或 CasADi。

```bash
bash racing/advanced/run.sh build
bash racing/explore/run.sh
```

[启动脚本](../racing/explore/run.sh)自动加载工作区的 `handoff/env.sh`，用 g++ 和 C++17 生成 `$OCL_WS/controllers/explore/explore.so`。[采集器](../racing/explore/collect.py)通过 ctypes 调用，启动时先检查错误束数、非数和零距离均被拒绝。沿用 [2.20 的仿真封装](../racing/advanced/simulator.py)，RCA2、sim1、JAX Pacejka、附着系数 0.75，激光种子 3110。原图用于生成物理环境与回波，原基线用于初始化与独立评分。

每次启动都会依次重置赛车，分别跑 `explore`、`fixed`、`center`、`slow`、`noBearing`，每组最多 68 s。日志写入仓库 `results/explore/`，不覆盖随课数据。`cross` 是真实后轴首次达到一圈基线长度的时刻，`done` 是仿真器终止标记。正常过线后继续记录，便于比较第二次经过同一段墙时的重影。`explore` 若提前终止，采集器会报错并保留上次完整记录，请先检查终端输出。

| 文件 | 频率与内容 | 谁使用 |
|---|---|---|
| 五个同名策略 CSV | 25 Hz，`t,v,steer,acc,wanted,sight,cap,ref,station,ey,contact` | 3.11 比较各组驾驶。末三列只作评分，终止行没有新动作。 |
| `observations.csv` | 100 Hz，后轮角速度、陀螺、加速度与已送达的转角目标 | 仅限 `explore`。6,801 个状态对应 6,800 个运动区间。 |
| `ranges.csv` | 25 Hz，无表头。首列时间，随后是从首束起以 5 为步长抽取的 216 个距离，按 m 存到毫米 | 仅限 `explore`。1,701 帧含终止帧，1,700 次驾驶决策。 |
| `truth.csv` | 100 Hz，后轴世界位姿、车速分量与实际轮角 | 仅限 `explore`。3.12、3.13 计算误差时单独读取。 |

用刚采集的记录复算时，第二个参数要指向新目录。若自行改了驾驶策略，需同步修改 [MATLAB 对照实现](../+lab/+racing/explore_step.m)和 [3.11 的一致性检查](../chapter3_11.m)，否则逐拍核对会报告差异。

```matlab
folder = 'results/explore';
drive = chapter3_11('on',folder);
front = chapter3_12('on',folder);
graph = chapter3_13('on',folder);
handoff = chapter3_14('on',folder);
disp(drive.replayMax)
disp(front.summary)
disp(graph.summary)
disp(handoff.summary)
```

本机复跑的八份 CSV 与随课文件逐字节一致。限速探索组 47.00 s 首次过线，无碰撞。3.12–3.14 的 SLAM 是离线顺序回放，默认在 MATLAB 给陀螺额外加 0.01 rad/s 零偏。用 `chapter3_12(false,folder,0)` 取消该扰动。3.14 复用第二章控制器做短时运动学推演，F1Tenth-INI 首圈仍由局部扫描驾驶。

<a id="planning"></a>

## 第三章　让 C++ 跟踪器执行自建图上的计划

[3.15–3.20](curriculum.md#s3-15) 共用 [3.13 的回环结果](lesson-3.13.md)。默认在仓库根目录运行 `plans = run_lab("3." + string(15:20));`。MATLAB 会从随课观测重建地图、计算路径和速度表，再核对[随课闭环记录](../data/RCA2/planning/)。不需要启动 INI。无 Image Processing Toolbox 时可以用 [3.15 的骨架像素](../data/RCA2/explore/skeleton.csv)完成后续计算。

**修改路线时，从哪里开始？** 整圈走线在 [`line_choices`](../+lab/+racing/line_choices.m)，局部障碍和观测在 [`detour_scene`](../+lab/+racing/detour_scene.m)，两种搜索在 [`detour_search`](../+lab/+racing/detour_search.m)。[试验配置](../+lab/+racing/plan_cases.m)决定目标速度、初始速度和排队拍数。`learned_track` 在同一会话里复用已建地图，若改动观测或建图逻辑，先在 MATLAB 执行 `clear lab.racing.learned_track lab.racing.slam_frontend`，并重新生成受影响的骨架与记录。

### 1　从 MATLAB 导出参考

```matlab
lab.racing.export_planning()
```

[导出器](../+lab/+racing/export_planning.m)把参考点、增益表、速度和控制参数写到 `results/planning/lines.json` 与 `detours.json`。单独重算一组可传 `"lines"` 或 `"detours"`。若绕行没有通过几何检查，请先看 `chapter3_19(false)` 的返回值并检查搜索预算。缺少可执行的路径对时会停止导出，不要把目录里上次的文件当成新结果。

### 2　在 WSL 中运行

在[已配置的工作区](#setup)中，从仓库根目录执行。

```bash
bash racing/planning/run.sh
```

[脚本](../racing/planning/run.sh)自动加载工作区 `handoff/env.sh`，构建第二章的 PI 与 LQR 控制器，运行两个 CTest。可加参数 `lines` 或 `detours` 只跑一组。[仿真脚本](../racing/planning/drive.py)用 INI 的 RCA2、sim1 和 JAX Pacejka，附着系数 0.75。原赛道起步位姿只供宿主将自建图原点对齐到仿真世界。控制器接收发车坐标系下的理想定位、车速和当前轮角。参考生成、搜索均不查询原图。单独测试定位误差可回到 [3.9](lesson-3.9.md)。

| 记录 | 闭环设置 | 如何判断结果 |
|---|---|---|
| `lines.csv` | 三条闭合路线各跑一次，初速和目标均为 1.6 m/s。每 40 ms 记录一行，无额外排队。 | 比较投影到各自路线终点的时间、横向偏差、转向饱和。短线特意放行超限参考，仍保留执行器限幅。 |
| `detours.csv` | 两条拟合路线各跑三档速度上限，入弯速度均为 1.6 m/s。每 10 ms 记录一行，40 ms 决策，排队一拍。 | 先按保留栅格检查接触，再检查末端位置与航向。到达路径末端只表示结束本次跟踪。 |

静态障碍由 MATLAB 在自建图上投射一帧扫描，先冻结场景搜索，再执行计划。INI 自身检查原始物理墙面。临时路障未加入其物理引擎，完整障碍只在事后以保留栅格复核车身，按首次接触截断。实验不包括撞击响应、在线定位或搜索期间车辆继续运动的闭环。全幅封路的制动备份见 [3.19](lesson-3.19.md)。

### 3　核对刚跑出的数据

```matlab
a = chapter3_16('on','results/planning');
b = chapter3_20('on','results/planning');
disp(a.summary)
disp(b.summary)
disp([a.replayMax;b.replayMax])
```

[逐拍核对](../+lab/+racing/planning_runs.m)从日志后轴位姿重算投影和控制指令，并检查实际下发的动作、队列和 10 ms 保持。比较容差为 $10^{-6}$，本机九次闭环的最大绝对差小于 $5\times10^{-11}$。`sent` 和 `appliedAcc` 为当前区间执行的指令，`delta` 为当前实际轮角。末行保留终点状态和投影，没有新控制动作，局部记录在非决策时刻的控制请求列也为空。改过规划器后要同步导出并复跑对应组，避免拿新表去核对旧动作。

<a id="traffic"></a>

## 3.21–3.24　怎样复现跟车和超车？

在 MATLAB 打开仓库根目录。下面两条路径都可离线使用。

```matlab
traffic = run_lab("3." + string(21:24),"results/chapter3");
disp(traffic{23}.summary)
disp(traffic{24}.decision)
[ini,runs] = lab.racing.traffic_ini();
disp(ini)
lab.racing.replay_traffic(runs{4},runs{5},0.80)  % 空格播放或暂停，方向键逐拍
disp(runs{5}.ticks(18:22,["t","passGap","exitGap","acc","appliedAcc","action"]))
```

- [3.21](lesson-3.21.md) 和 [3.22](lesson-3.22.md) 直接从自建栅格和车身矩形生成激光。要改量测或状态模型，从 [traffic_scan](../+lab/+racing/traffic_scan.m)、[traffic_track](../+lab/+racing/traffic_track.m)、[traffic_predict](../+lab/+racing/traffic_predict.m) 入手。
- [3.23](lesson-3.23.md) 和 [3.24](lesson-3.24.md) 默认在 MATLAB 里跑闭环。改[前车脚本](../+lab/+racing/traffic_scene.m)只影响模拟量测与评分。改[跟车](../+lab/+racing/traffic_follow.m)或[超车](../+lab/+racing/traffic_pass.m)策略后，先用 `r = lab.racing.traffic_run("shift","roll",2)` 检查单组实验。第三个参数是纵向延迟拍数。
- [traffic_ini](../+lab/+racing/traffic_ini.m) 用[随课记录](../data/RCA2/planning/traffic.csv)替换自车状态更新。每组从头合成扫描、估计、决策，按 $10^{-6}$ 容差校验送入 INI 的轮角目标和排队后加速度。`trial` 1–6 依次为急停定距、急停时距、保持路线滚动超车、横移一次决定、横移滚动重选、窄道滚动重选。修改策略后要重新跑闭环才能评价新策略。

### 换成 INI 自车重新采集

沿用 [WSL 工作区](#planning)，先在仓库根目录执行以下命令，保持终端打开。

```bash
bash racing/planning/run.sh traffic
```

等到终端打印 `Traffic plant ready` 后，在 180 s 内从同一仓库的 Windows MATLAB 执行以下命令。一次只运行一个采集会话。

```matlab
live = lab.racing.traffic_ini("live");
disp(live)
[local,runs] = lab.racing.traffic_ini("local");
disp(local)
```

[WSL 端](../racing/planning/traffic.py)用第二章的 `make_world` 启动一辆 INI sim1，附着系数 0.75。控制、虚拟前车与激光都在 MATLAB 端，未调用 C++ 跟踪器。先把发车系下的后轴位姿变换为 INI 的质心位姿，之后每收到一条指令，向前推进四个 10 ms 步，返回各步后轴位姿、车速和实际轮角。两端在 `results/traffic` 下按会话标识和连续序号交换数据，仿真时钟随指令前进。文件往返的墙钟时间不计入 80 ms 纵向队列，这组实验不能用于评估实时性。

`live` 写 `results/traffic/traffic.csv`，不覆盖随课文件。`local` 从该文件重放，只有重放才有 `replayMax`。每行按 `trial,step,xR,yR,psi,v,wheel,steer,appliedAcc` 排列，单位为 m、rad、m/s、rad、rad、m/s²。第 0 行为初值，之后每行记录抵达该物理步时的状态与刚执行的动作。末批固定返回四步，评分截到首次接触或倒车。首次出现 $v_x<-10^{-6}$ m/s 记为 `reverse`。物理墙由 INI 另查，自建图、窄道和对手车身由 MATLAB 在同一时间轴上检查。

<a id="mission"></a>

## 3.25–3.26　从冷启动连续验收

在仓库根目录打开 MATLAB。第一步只改一项条件，第二步把整辆车接起来。

```matlab
diagnosis = chapter3_25(false);
disp(diagnosis.effects)
disp(diagnosis.timeline)
mission = chapter3_26();
disp(mission.summary)
disp(mission.changes)
disp(mission.replayMax)
failed = chapter3_26(false,"sparse"); % 复算前向回波较稀的失败记录
disp(failed.summary)
```

[3.25](lesson-3.25.md) 的空场圈采用 2.4 的 MATLAB 动力学。另四组遇车实验只覆盖直道。要改配对条件，查看 [diagnose_lap](../+lab/+racing/diagnose_lap.m) 和 [diagnose_traffic](../+lab/+racing/diagnose_traffic.m)。

[3.26](lesson-3.26.md) 默认读取[一次从静止开始的 INI 采集](../data/RCA2/mission/)，从第一帧重新运行驾驶器。每次重放都需建图和匹配，耗时比只画曲线长。`mission.replayMax` 取驾驶阶段标记、转角目标和实际下发加速度逐项对照的最大绝对差，要求小于 $10^{-6}$。若更改了驾驶算法，旧日志只适合分析原动作，需要重新闭环采集。

### 重采整车记录

先完成[无图首圈的 WSL 环境准备](#explore)，保留第二章 `advanced` 的编译结果。在 WSL 的仓库根目录启动一个终端。

```bash
bash racing/explore/run.sh mission
```

看到 `Mission ready` 后在 180 s 内从同一仓库的 Windows MATLAB 启动。保持 WSL 进程运行，一次只开一个采集会话。

```matlab
live = chapter3_26(false,"live");
disp(live.summary)
local = chapter3_26(false,"local");
disp(local.replayMax)
```

`live` 与 `local` 分别写入和复算 `results/mission/`。文件中保留自己的实验结果，不会覆盖随课记录。更换首圈观测时，需用 Image Processing Toolbox 从当前地图提取骨架。没有该工具箱时仅使用随课的[同一回环骨架](../data/RCA2/explore/skeleton.csv)复算原实验。任务时钟上限为 300 s，Python 进程把 INI 本次试验的物理步预算调至 30,010，独立查碰撞标志。仿真按命令同步推进，计算和文件交换耗时不计入圈时，不能据此判断实时部署性能。

| 文件 | 采样与单位 | 使用边界 |
|---|---|---|
| `drive.csv` 前四列 | `step` 为从 0 开始的物理步数，`race` 标记该步使用的驾驶器，`steer` 为轮角目标 rad，`acc` 为已送达加速度 m/s² | 第 0 步是初值。其余各行的命令作用于抵达这一行的区间。连续四步持有同一命令。 |
| `drive.csv` 中间四列 | `omegaRear` 后轮角速度 rad/s、`gyroZ` 陀螺 rad/s、`ax,ay` 加速度 m/s² | 自车速度由后轮角速度换算。在线航位推算使用轮速和陀螺，实际轮角由已发指令与舵机模型推算。 |
| `drive.csv` 最后五列 | 发车系后轴 `xR,yR,psi`，车速 `vx`，INI 接触标志 `contact` | 仿真端叠加临时目标、判过线与事后评分。不给驾驶器。 |
| `ranges.csv` | 首列为 `step`，随后距离均为 mm。原始 1,080 束按 0 起编号，先存 `0:5:1075`，再存 `415:664` 中未存过的 200 束 | 每 40 ms 一帧。只存 INI 墙面回波。脚本目标按距离遮挡墙面，漏帧由仿真端按同一规则注入。 |
| `sparse-drive.csv` 和 `sparse-ranges.csv` | 先前 216 束实验从物理步 18,357 和激光步 18,360 起的记录，后者仅有步号和 216 个量程 | 两次采集在分岔前的物理记录与对应 216 束逐值相同。`"sparse"` 复用相同前缀，之后使用失败组自己的命令、传感器和真值，一直核对至倒车。 |

[仿真服务](../racing/explore/mission.py)从静止只重置一次。首圈 C++ 的每拍输出都与 MATLAB 复算值核对，控制切换后仍在同一辆车上继续。主程序分成[传感器交换](../+lab/+racing/mission_link.m)、[连续运行](../+lab/+racing/mission_run.m)、[驾驶决策](../+lab/+racing/mission_step.m)和[独立判分](../+lab/+racing/mission_score.m)。检查失败时，先看 `mission.status`、`mission.checks` 和 `mission.changes`，再对照[第三章验收表](chapter3-review.md)。

## 查旧实验和运行脚本

以下仍用原赛车实验 2.1–2.16 的编号。旧的 MATLAB 入口改为 `experiment2_XX`，C++ 工程目录与日志路径沿用原编号。[新旧编号对照](experiment-index.md)

**只想先看车怎么跑，打开 MATLAB 就够了。** 把当前文件夹设为含有 `experiment2_01.m` 的仓库根目录，保留 `+lab/+racing` 的目录结构。以下示例在 Windows MATLAB R2026a 下使用。选 [2.8](experiment-2.8.md)，看一条已经算出的转向指令怎样被丢弃。

```matlab
[r,fig] = experiment2_08();
disp(r.summary(:,{'mode','status','seconds','ticksLate','failures'}))
lab.racing.replay_benchmark(r.pair,'on','',3.28)
b = r.pair.runs{2};
disp(b(82:84,{'t','steer','sent','wheel','brake','late'}))
```

回放停在 3.28 s。按左右方向键逐拍检查，空格继续或暂停。日志 `tick=82` 对应第 $k=83$ 拍，即 MATLAB 第 83 行。随课记录中，`steer` 已降到 0.119 rad，`sent` 仍是上一拍的 0.243 rad。图中显示的实际前轮角 `wheel` 约为 0.206 rad。这三个数分别回答了求解器想做什么、车收到什么、舵机现在转到哪里。

| 想做的事 | 所需环境 | 从哪里读结果 |
|---|---|---|
| 看图、逐拍回放、复算讲义里的例子 | Windows MATLAB | [随课数据](../data/RCA2/)与本地 MATLAB 计算 |
| 修改 MATLAB 预测模型或代价，研究它给出的动作 | Windows MATLAB | 直接检查求解函数输出，见[动手修改](#edit) |
| 让改过的控制器在 F1Tenth-INI 中实际跑一遍 | Windows 编辑与查看，WSL 编译、执行 | [前五节](#early)用 `results/lesson-2.x/`，[后十一节](#advanced)用 `results/advanced/` |

## 1　按节查看随课实验

每行的调用都可以独立运行。`[r,fig] = experiment2_07('off');` 会计算并生成隐藏图，适合只查表，查完可用 `close(fig)` 关闭。`'on'` 和 `'off'` 只控制显示。**任何 `chapter2_XX` 入口都不会启动 INI、编译 C++ 或重新训练 SAC。**

| 小节 | MATLAB 命令 | 接着看什么 |
|---|---|---|
| [2.1](experiment-2.1.md) 自行车与 PID | `r = experiment2_01();` | 默认播放 MATLAB 两档速度。另用 `a = lab.racing.compare_ini(); lab.racing.replay(a)` 看 INI 两档速度 |
| [2.2](experiment-2.2.md) 舵机和时序 | `r = experiment2_02();` | `lab.racing.replay(r.pairs(1))` 比较低速下 20 和 40 ms。`r.ini` 是 INI 汇总 |
| [2.3](experiment-2.3.md) 动力学 | `r = experiment2_03();` | `lab.racing.play_dynamics(r)` 看打轮换向。`r.yaw`、`r.pulses`、`r.closed` 分别比较赛道预测、脉冲、闭环 |
| [2.4](experiment-2.4.md) LQR 与前馈 | `r = experiment2_04();` | `lab.racing.replay(r.pairs(2))` 对比高速 PID 与 TVLQR。换成 `r.feedforward(2)` 隔离前馈 |
| [2.5](experiment-2.5.md) 观测误差 | `r = experiment2_05();` | 看诊断图和 `r.prototype`、`r.summary`，比较真实偏差与转向抖动 |
| [2.6](experiment-2.6.md) 轨迹反馈 | `r = experiment2_06();` | iLQR 与 iLQG，另看 `r.quiet` 中关闭执行扰动的结果 |
| [2.7](experiment-2.7.md) 滚动优化 | `r = experiment2_07();` | 线性化 MPC 与 NMPC。`r.linear` 和 `r.local` 是短窗口求解 |
| [2.8](experiment-2.8.md) 实时交付 | `r = experiment2_08();` | 正常与迟到。无效观测组另见 `r.failure` |
| [2.9](experiment-2.9.md) 从地图选线 | `r = experiment2_09();` | 正常附着与低附着下沿用原计划 |
| [2.10](experiment-2.10.md) 速度重规划 | `r = experiment2_10();` | 同一低附着路面和已更新的模型，比较新旧速度计划 |
| [2.11](experiment-2.11.md) 联合优化 | `r = experiment2_11();` | MPCC 贴近既定赛线与自主选线 |
| [2.12](experiment-2.12.md) 残差模型 | `r = experiment2_12();` | GP-iLQG 与 GP-MPC，另看独立验证圈 `r.quality` |
| [2.13](experiment-2.13.md) 终端记忆 | `r = experiment2_13();` | 首轮 GP-MPC 与 LMPC，按 `entryS`、`exitS` 分开看弯道用时 |
| [2.14](experiment-2.14.md) 融合 | `r = experiment2_14();` | 第三轮基准与融合，另看 `r.summary` 的四组、三轮数据 |
| [2.15](experiment-2.15.md) 强化学习 | `r = experiment2_15();` | 相同冻结 SAC 策略跑两种附着。`r.training` 是随课训练记录 |
| [2.16](experiment-2.16.md) 陌生路面 | `r = experiment2_16();` | 回放选中 SAC 首次和追加练习后两次运行。总表含九种方法，`r.practice` 单列练习 |

**2.6–2.16 共用一个回放器。** 先执行表中任一行，再运行下列命令。两辆车按仿真时间同步。先碰墙或完赛的一辆会停在自己的最后一帧。车身图标为便于观察做了放大，碰撞以日志为准。

```matlab
disp(r.summary)
lab.racing.replay_benchmark(r.pair)       % 空格、左右方向键、Home、End
% 可选，在 Windows 上导出无声视频
if ~isfolder('results'), mkdir('results'); end
lab.racing.replay_benchmark(r.pair,'off','results/replay.mp4')
```

`r.pair` 只选两次有代表性的运行。想换对照组，可在同一节、同一套道路几何上按 `id` 选日志。例如比较 2.7 中同一种子下的离线反馈和在线重算。

```matlab
[r,fig] = experiment2_07('off');
close(fig)
p = r.pair;
ids = ["control_ilqr_2602" "control_nmpc_2602"];
[found,idx] = ismember(ids,r.summary.id);
assert(all(found))
p.labels = ["iLQR" "NMPC"];
p.status = r.summary.status(idx)';
for j = 1:2
    p.runs{j} = lab.racing.race_log(r.folder,ids(j));
end
lab.racing.replay_benchmark(p)
```

<a id="setup"></a>

## 2　准备 WSL 运行环境

以下步骤假设已经有**独立安装好的** F1Tenth-INI 工作区。课程仓库包含控制器、实验脚本和随课数据，第三方仿真器、Python 环境与构建缓存另放。默认相对位置如下。

```text
Projects/
├── GitRepo/Optimal-Control-Lab/         ← MATLAB 与终端的当前目录
│   ├── +lab/+racing/                  ← MATLAB 建模与求解
│   ├── racing/                        ← C++ 核心、绑定和 Python 实验
│   ├── data/RCA2/                     ← 随课基准
│   └── results/                       ← 本机导出与本机实测
└── Optimal-Control-Lab-Workspace/
    ├── handoff/env.sh
    ├── .venv/
    ├── src/f1tenth_development_gym/
    └── controllers/                   ← CMake 构建产物
```

在仓库根目录打开 PowerShell，运行 `wsl.exe -d Ubuntu-24.04`。下文标注 `bash` 的代码块都在这个 WSL 终端执行。`pwd` 应显示仓库根目录。如果进入了 Linux 主目录，先用 `cd` 切换到 `/mnt/` 下的仓库路径。

```bash
pwd
test -f experiment2_01.m
# 工作区若在其他位置，先设置 OCL_WS 为其 WSL 绝对路径
source "${OCL_WS:-../../Optimal-Control-Lab-Workspace}/handoff/env.sh"
printf '%s\n' "$OCL_WS" "$F1_ROOT" "$PYTHON"
"$PYTHON" -V
"$PYTHON" -m pip check
"$PYTHON" -m nanobind --cmake_dir
command -v cmake ninja c++
```

脚本每次都会自行加载 `handoff/env.sh`。本机基准使用 WSL 2 Ubuntu 24.04、GCC 13.3、CMake/Ninja、Python 3.11.18、nanobind 2.9.2、JAX 0.4.38 CPU、INI `ce97c386`。车辆由 [make_world](../racing/lesson21/experiment.py) 建立，采用 RCA2、`sim1` 车参和 JAX Pacejka。课程批处理直接推进这辆车，终端输出试验记录，**可视化窗口在 MATLAB 打开**。工作区根部的 `run.sh` 是独立演示入口。

<a id="early"></a>

## 3　重跑 2.1–2.5

每节选一行，从左到右依次在 MATLAB、WSL、MATLAB 执行。`export_*` 把该节的参数、样本和参考值写入对应的 `results/lesson-2.x/`。第二列命令从仓库根目录运行。

| MATLAB 导出 | WSL Bash 编译并跑 INI | MATLAB 读取新记录 |
|---|---|---|
| `lab.racing.export_case()` | `bash racing/lesson21/run.sh compare` | `r = lab.racing.compare_ini('results/lesson-2.1');` |
| `lab.racing.export_timing()` | `bash racing/lesson21/run.sh timing` | `r = experiment2_02('on','results/lesson-2.2');` |
| `lab.racing.export_dynamics()` | `bash racing/lesson21/run.sh dynamics` | `r = experiment2_03('on','results/lesson-2.3');` |
| `lab.racing.export_tracking()` | `bash racing/lesson21/run.sh tracking` | `r = experiment2_04('on','results/lesson-2.4');` |
| `lab.racing.export_noise()` | `bash racing/lesson25/run.sh` | `r = experiment2_05('on','results/lesson-2.5');` |

- 2.1 的 `compare` 已先逐拍核对 C++ 与 MATLAB。只想检查移植，可改用 `replay`。两档速度在 INI 中都碰墙是随课基准的实际结果，移植一致性和车辆能否完成任务要分开看。
- 2.2 的新目录会检查十份时序轨迹并重写汇总。2.3 只替换打轮实验，赛道输入仍取随课四条轨迹。2.4 只替换 LQR 系列记录，PID 对照仍取随课数据。
- 2.5 的 `observations.csv` 按 `mode,seed` 分组。`xObs,yObs,yawObs,vxObs,wheelObs` 是估计包，`turn` 和 `applied` 分别是转向请求与实际施加的目标。末行是终止状态。具体审计见[观测协议](experiment-2.5.md#observation-protocol)。

<a id="advanced"></a>

## 4　重跑 2.6–2.16

### 先准备共享输入

可以直接从 2.6 开始，无需先跑前五节。所有正式任务都用同一个 `results/advanced/`，会写入同名文件。要保留旧实验，先单独存放完整目录。不要在同一目录同时启动多个任务。

在 MATLAB 中依次执行。第一步从占据图提取赛道几何，需要 Image Processing Toolbox。第二步读第一步生成的 `section.csv`，输出七组固定初值的动作序列。

```matlab
lab.racing.export_racing()
lab.racing.opt_export()
```

若沿用随课几何和数值基准，也可以**用以下 WSL 命令代替这两步**。它只复制输入，不复制任何实测圈次。已有本地导出时请跳过，避免覆盖刚生成的参考解。

```bash
mkdir -p results/advanced
cp data/RCA2/advanced/{section,map,normal,low}.csv \
   data/RCA2/advanced/reference-*.csv results/advanced/
```

### 跑完整组

在 WSL 中只需一条命令。若只想复现其中一节，跳到下表。

```bash
bash racing/advanced/run.sh all
```

[运行脚本](../racing/advanced/run.sh)用 CMake 构建 `ocl_race` 与 `ocl_pid21` 两个 Python 扩展并跑 CTest。随后核对两张规划表和七组 MATLAB 参考解。通过后，[实验入口](../racing/advanced/benchmark.py)依次执行 `fallback → control → planning → learning → sac → blind1 → blind2 → extra → archive`。省略任务名也会运行 `all`。这里的范围为 2.6–2.16，使用随课 SAC 权重，含陌生路面追加学习。2.1–2.5 和从零训练 SAC 要另行运行。

整组完成时应看到 `Archive: … verified episodes, … control ticks.`。[归档检查](../racing/advanced/archive.py)会核对试验数量、时钟、动作范围、迟到保持、完赛状态与练习预算，输出 `results/advanced/bundle/`。只有汇总表出现时，某些运行可能还没结束。先看终端是否正常退出，再读最后的结果。

### 只重跑一节

命令格式为 `bash racing/advanced/run.sh control`，将最后一个单词替换为下表的任务名。除 `build` 外每个任务都会重做数值核对。每次启动闭环任务时，脚本都会从 `map.csv` 生成 `lap.csv` 和 `replan.csv`，因此单跑 S 弯也要准备地图。

| 任务名 | 运行内容 | 除共享输入外，还需要什么 |
|---|---|---|
| `build` | 编译与 CTest，随后退出 | 无需 MATLAB 导出 |
| `verify` | 只核对移植，查看 `parity.csv` | 无需前序试验 |
| `smoke` | 四次 S 弯、两次整圈，写入 `demo.csv` 和 `firstlap.csv` | 用于检查接口，正式章节入口读取另外的表 |
| `control` | 2.6–2.8，生成 `control.csv`、`quiet.csv`、`timing.csv` | 可直接运行 |
| `fallback` | 2.8 末尾的连续故障实验，生成 `consecutive.csv` 和 `fallback.csv` | 独立于 `control`，仅跑 `control` 不含此例 |
| `planning` | 2.9–2.11，含 `plan`、`surface`、`aware`、`replanned`、`contour`、`hidden` 六张表 | 可直接运行。单独的 `aware` 只补做其中一组 |
| `learning` | 2.12–2.14，采集训练与验证圈，生成 GP、终端记忆、`gpfeedback.csv` 和 `learn.csv` | 可直接运行，内部自行采集历史 |
| `sac` | 2.15，核对策略并重新跑四次完整 INI 闭环 | [随课策略](../data/RCA2/policy/sac.txt) |
| `blind1`、`blind2` | 2.16，分别跑两种陌生路面，各自包含首次、练习和复测 | 先跑 `learning` 生成 `basis.csv`、`inverse.csv`、`memory.csv`，另需随课策略和 Q 网络 |
| `extra` | 2.16，侧滑复查与新种子复测 | 先跑 `learning`、`blind1`、`blind2`，会读取各自追加学习后的策略 |
| `archive` | 检查并打包已有的整套结果，无新闭环 | 全部正式任务含 `fallback` 都已完成，`smoke` 可省 |

例如只重跑 2.16，以下四步就能供 `experiment2_16` 使用。两组测试独立从初始策略出发，第二组不会继承第一组的追加学习。

```bash
bash racing/advanced/run.sh learning
bash racing/advanced/run.sh blind1
bash racing/advanced/run.sh blind2
bash racing/advanced/run.sh extra
```

SAC 脚本默认绑到 CPU 0–3。如果 `taskset` 报亲和性错误，先用 `taskset -pc $$` 查看允许的编号，再将 `SAC_CORES` 设为可用范围。要从随机初始化训练，可在 WSL 执行 `bash racing/lesson215/run.sh train`，再用 `bash racing/lesson215/run.sh verify --folder results/lesson-2.15/sac` 核对。重新训练只写本地输出。统一评测由 [final.py](../racing/advanced/final.py) 的 `POLICY` 指定起始权重，追加学习还要核对 [adapt.py](../racing/lesson215/adapt.py) 的 `--base` 目录，确保策略和 Q 网络来自同一次训练。训练输出不会自动接入这两处。

### 确认图上真是刚跑的车

运行 `control` 后，回到 MATLAB 选择输出目录。`r.folder` 用于确认数据来源。比较本轮的 `id`、步数和终点与终端打印值，再看指令。要读其他节，替换入口编号即可。

```matlab
[r,fig] = experiment2_07('on','results/advanced');
disp(r.folder)
id = "control_nmpc_2601";
t = r.summary(r.summary.id==id,:);
a = lab.racing.race_log(r.folder,id);
assert(height(t)==1 && height(a)==t.steps+1)
disp(t(:,{'id','status','seconds','stop','steps','p95Us'}))
disp(a(end,{'t','s','v'}))
lab.racing.replay_benchmark(r.pair)
```

[读取函数](../+lab/+racing/race_log.m)优先找指定目录中的 `<id>.csv`，其次读取**同一目录**的 `traces.mat`。默认 `experiment2_07()` 读取 `data/RCA2/advanced/`，即使本机刚跑过 INI 也不会自动切换。完整归档后也能传入 `'results/advanced/bundle'`，对应打包时的快照。只重跑单项后应直接读 `'results/advanced'`，旧快照和已打开的 MATLAB 变量都不会自己更新。2.15 图中的预训练曲线固定来自随课 `policy/training.csv`。

## 5　如何读日志与比较成绩

以下字段适用于[原实验 2.6 起的统一日志](../racing/advanced/simulator.py)。`t` 为仿真秒数，每个动作通常维持四个 10 ms 物理步。碰撞可以提前结束一个周期。每次运行的数据有 `steps + 1` 行，最后一行只保留末状态，动作和耗时的零是占位值。

先用汇总表的 `id` 对应逐拍文件。`mode` 是本组实验的对照名称，`solver` 是底层求解方式，`mu` 是测试车的实际附着系数，`nominal` 是实验给预测模型配置的附着系数。SAC 不读取这两个附着字段。

| 数据 | 字段与单位 |
|---|---|
| 送入控制器的估计 | `sh,yh,ph,vh,dh` 依次是估计后轴里程 m、横向位置 m、航向误差 rad、纵向速度 m/s、实际轮角估计 rad。左为正 |
| 独立评分与绘图 | `s,ey,epsi,v,wheel` 是对应真值。`xCG,yCG,yaw` 为质心位姿，`vy,yawRate,slip` 为侧向速度、横摆角速度、质心侧偏角。`yref,vref` 在真实里程上查询，仅用于评价 |
| 交付与执行 | `steer,acc` 是请求，`sent,brake` 是调度后下发的转角目标 rad 与有符号加速度 m/s²。`brake>0` 表示加速。无效输入时请求字段填回退值 |
| 求解与计时 | `iterations,accepted` 为迭代次数与接受改进次数。`violation` 为预测边界松弛量 m。`us` 是在线请求耗时 μs，`late` 表示本拍按迟到处理 |

[教材 2.11 的监督记录](lesson-2.11.md)另列 `appliedSteer,appliedAcc` 作为延迟队列出口。[2.20 的验收记录](lesson-2.20.md)中 `sent,brake` 已是队列出口。逐拍比较时要先确认字段处在同一环节。

- **同样的噪声要在哪一层比较？** 估计包先在质心位姿、速度和实际轮角上加噪，再独立投影。相同种子配对的是各拍的标准化随机样本。`control`、`timing` 和 `fallback` 还在下发后、最终限幅前加入相对标准差 0.32 的乘性扰动，`quiet` 只关闭这项，`gpfeedback` 使用 0.18。`sent` 与 `brake` 记录的是扰动前指令。
- **先查 `status`，再比时间。** `seconds` 是到本次停止的仿真时间。只有 `finished` 的 `valid` 可作完赛成绩。`contact` 表示碰墙，`terminated` 是 INI 提前终止（本组两次均在 80.01 s），`timeout` 是外层程序跑到时间上限（路段 24 s、整圈 85 s），`budget` 是练习步数耗尽。2.16 每种方法在每种路面上各有 1,100 步练习，失败也消耗预算。`first` 和 `post` 用同一评测种子，不将练习圈当成绩。
- **对准同一个弯。** S 弯从 24 m 起步到 44 m，计时含起步段，误差在 28–44 m 每 0.1 m 取首次前向经过的插值。整圈采用约 97.85 m 的地图基线，约每 0.1 m 取一点。`rmsCm`、`peakCm` 针对 `ey-yref`，`speedRms` 针对 `v-vref`。自主选线时偏离规划线未必是失败，优先看完赛与圈时。不同基线的同一里程数不一定代表同一位置。
- **区分算法用时和仿真时间。** `setupMs` 单列准备时间。`meanUs,p95Us,maxUs` 统计在线请求，包含绑定开销，未覆盖定位、交付和物理仿真。`ticksLate` 既可能来自实测超过 40 ms，也可能是人为置位。`forced` 合计故意迟到和注入坏观测，`failures` 单列求解请求异常。实测耗时会随机器负载变化。

<a id="edit"></a>

## 6　改第一行控制代码

先隔离一拍。例如把 2.7 的预测窗口从 20 拍改到 10 拍，保持同一个估计状态和零初值，观察第一条指令。

```matlab
route = readmatrix('data/RCA2/advanced/section.csv');
x = [29.25 .04 -.035 2.7 .065];         % s, ey, epsi, vx, wheel
for H = [20 10]
    [U,info] = lab.racing.opt_solve(route,x,zeros(H,2),struct('iterations',3));
    disp([H U(1,:) info.accepted])      % 拍数、转向目标、加速度、接受改进次数
end
```

这是固定输入的局部求解。要观察下一拍估计和实际车速是否改善，把实验设置同步到闭环后再重跑。只改预测窗口时，可在 [benchmark.py](../racing/advanced/benchmark.py) 的 `Bench.control` 中给 `nmpc` 设置 `dict(horizon=10)`，保留原种子和其他方法，重跑 `control`，与随课 20 拍基准对照。 2.7 图 A 始终是 15 拍的 MATLAB 移植检查，闭环窗口的变化要看图 B–D 和逐拍日志。

| 想修改的部分 | 原型或实验配置 | 部署或验证 |
|---|---|---|
| PID、轮胎、前馈和噪声 | [scenario](../+lab/+racing/scenario.m)、[tire_params](../+lab/+racing/tire_params.m)、[tracking_design](../+lab/+racing/tracking_design.m)、[noise_design](../+lab/+racing/noise_design.m) | [PID](../racing/lesson21/controller.cpp)、[轮胎](../racing/lesson23/dynamics.hpp)、[Tracker](../racing/lesson24/controller.cpp) |
| 一步预测、代价与输入约束 | [opt_step](../+lab/+racing/opt_step.m)、[opt_solve](../+lab/+racing/opt_solve.m) | [model.hpp](../racing/advanced/model.hpp)、[solver.hpp](../racing/advanced/solver.hpp) |
| 热启动与回退 | [调用顺序](../racing/advanced/simulator.py) | [controller.hpp](../racing/advanced/controller.hpp) 内的 `prepare → request → acknowledge`，异常走 `fallback` |
| 规划、GP 与历史 | [lap_plan](../+lab/+racing/lap_plan.m)、[fit_race_gp](../+lab/+racing/fit_race_gp.m) | [规划器](../racing/lesson29/lap_plan.hpp)、[数据拟合与更新](../racing/advanced/learning.py) |
| 策略训练与推理 | [train.py](../racing/lesson215/train.py)、[sac.py](../racing/lesson215/sac.py) | [policy.hpp](../racing/lesson215/policy.hpp)、[数值自检](../racing/lesson215/verify.py) |

若改变了预测方程或求解算法，要让两端同步，并重新用 `lab.racing.opt_export()` 生成参考值。运行 `bash racing/advanced/run.sh verify`，检查七组短窗口动作最大绝对差是否在 `1e-6` 内。再用同一组种子重跑对应实验。**逐拍一致只回答移植是否正确，控制效果要由新闭环回答。**
