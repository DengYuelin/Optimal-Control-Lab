# Optimal Control Lab

[课程目录 · Curriculum](docs/curriculum.md) · [课程图册 · Course map](docs/course-map.pdf) · [实验对照 · Experiment index](docs/experiment-index.md) · [赛车复现 · Racing guide](docs/racing-run.md) · [总体规划 · Roadmap](docs/roadmap.md)

**课程共 43 节。** 第一章 23 节用 MATLAB 从小车停车讲到三维四旋翼飞行，逐步引入模型误差、约束与学习控制。第二章 20 节把控制器移植到 C++，用同一辆 F1Tenth-INI 仿真赛车检验实时性和可靠性。第三章的传感器融合、建图与规划列为后续工作。

**The 43-lesson curriculum** starts with 23 MATLAB lessons on control design, from stopping a cart to flying a 3D quadrotor. The next 20 lessons test C++ controllers in F1Tenth-INI under noise, delays and changing grip. Sensor fusion, mapping and planning are reserved for a future chapter.

## 从第一章开始 · Start here

在 MATLAB 中把仓库根目录设为当前文件夹。1.1–1.3 共用[同一辆小车](+lab/+examples/cart_setup.m)，1.4–1.7 使用[同一个单摆](+lab/+systems/pendulum.m)，1.8–1.12 沿用[小车倒立摆的起摆参考](+lab/+cartpole/reference.m)。1.13–1.14 建立三维四旋翼模型，1.15–1.19 和 1.21–1.22 使用[同一条三维通道](+lab/+flight/path.m)，1.20 和 1.23 回到最初的小车。每节都可独立运行，直接输入入口名会打开图窗并打印对照表。

| 教材与讲义 | MATLAB 入口 | 要验证的问题 |
|---|---|---|
| [1.1　限时停车与 LQR](docs/lesson-1.1.md) | [`chapter1_01`](chapter1_01.m) | 只给 0.8 s，车离线更近时是否已经停稳？ |
| [1.2　跟车与抗恒力](docs/lesson-1.2.md) | [`chapter1_02`](chapter1_02.m) | 前馈和积分分别能消除哪种偏差？ |
| [1.3　读数不等于位置](docs/lesson-1.3.md) | [`chapter1_03`](chapter1_03.m) | 编码器能否区分车偏了和表偏了？同一读数为何会给出两种指令？ |
| [1.4　自由摆的能量](docs/lesson-1.4.md) | [`chapter1_04`](chapter1_04.m) | 电机没有出力，模拟的单摆为何能越过顶部？ |
| [1.5　沿起摆轨迹纠偏](docs/lesson-1.5.md) | [`chapter1_05`](chapter1_05.m) | 直立点的增益能否管整个起摆？电机限幅后还能恢复吗？ |
| [1.6　一拍动作的长期影响](docs/lesson-1.6.md) | [`chapter1_06`](chapter1_06.m) | 首拍力矩为零，总代价对它的导数为什么不为零？ |
| [1.7　自己求起摆动作](docs/lesson-1.7.md) | [`chapter1_07`](chapter1_07.m) | iLQR 与 DDP 从相同的第一步出发，什么时候开始不同？ |
| [1.8　起摆与接管](docs/lesson-1.8.md) | [`chapter1_08`](chapter1_08.m) | 摆角相同，角速度不同。此时让 LQR 接管，小车要跑多远？ |
| [1.9　杆长辨识](docs/lesson-1.9.md) | [`chapter1_09`](chapter1_09.m) | 下一拍预测不准，先减小积分步长还是重估杆长？ |
| [1.10　用力越大，波动越大](docs/lesson-1.10.md) | [`chapter1_10`](chapter1_10.m) | 控制器少用力和滤波器修正读数，各能解决什么问题？ |
| [1.11　未知残差与 GP-iLQG](docs/lesson-1.11.md) | [`chapter1_11`](chapter1_11.m) | GP 预测得更准，闭环代价一定会下降吗？ |
| [1.12　何时改计划？](docs/lesson-1.12.md) | [`chapter1_12`](chapter1_12.m) | 受推后重新求解和缩短预测窗口，效果有何不同？ |
| [1.13　四个桨能控制什么？](docs/lesson-1.13.md) | [`chapter1_13`](chapter1_13.m) | 侧飞时，保持悬停推力会掉多少高度？ |
| [1.14　怎样表示姿态误差？](docs/lesson-1.14.md) | [`chapter1_14`](chapter1_14.m) | 同一个姿态换个四元数符号，为什么动作变了？ |
| [1.15　给了路径就能飞吗？](docs/lesson-1.15.md) | [`chapter1_15`](chapter1_15.m) | 把同一路径的飞行时间减半，哪些桨会超限？ |
| [1.16　惩罚和约束](docs/lesson-1.16.md) | [`chapter1_16`](chapter1_16.m) | 已经限制推力，为什么还会飞出通道？ |
| [1.17　怎样解有约束的问题？](docs/lesson-1.17.md) | [`chapter1_17`](chapter1_17.m) | 局部 QP 可行，推演到非线性模型上还可行吗？ |
| [1.18　只迭代一次行吗？](docs/lesson-1.18.md) | [`chapter1_18`](chapter1_18.m) | 突遇侧风，收到观测之后还有多少工作要做？ |
| [1.19　只靠仿真选动作](docs/lesson-1.19.md) | [`chapter1_19`](chapter1_19.m) | 增加采样数，是否每次都能找到安全动作？ |
| [1.20　谁来检查动作？](docs/lesson-1.20.md) | [`chapter1_20`](chapter1_20.m) | 满足连续时间制动条件，指令保持 400 ms 后还安全吗？ |
| [1.21　允许自己决定进度](docs/lesson-1.21.md) | [`chapter1_21`](chapter1_21.m) | 换掉固定时刻表，逆风时能否更快穿过通道？ |
| [1.22　第二次飞能学到什么？](docs/lesson-1.22.md) | [`chapter1_22`](chapter1_22.m) | 同一次飞行中，哪些信息能改进模型，哪些能评价未来？ |
| [1.23　能直接学动作吗？](docs/lesson-1.23.md) | [`chapter1_23`](chapter1_23.m) | 策略的平均动作相同，实际回报为什么仍会不同？ |

[第一章综合练习](docs/chapter1-review.md)用 1.21 的第 7 条仿真记录，排查预测在界内、执行却越界的原因。

```matlab
chapter1_01
[r,fig] = chapter1_02(); disp(r.summary)
[s,f] = chapter1_03(); disp(s.bayes.scores)
[swing,f] = chapter1_05(); disp(swing.summary)
lab.examples.replay_pendulum(swing)          % Play, pause and seek in 1.4, 1.5 or 1.7
[cart,f] = chapter1_08(); disp(cart.summary)
lab.cartpole.replay(cart)                    % Replay the selected run in 1.8 to 1.12
[flight,f] = chapter1_15(); lab.quad.replay(flight)
[pair,f] = chapter1_21(); lab.flight.replay(pair,[4 6])
book = run_lab("1." + string(1:23),"results/chapter1"); % export without opening windows
```

Use strings for lesson IDs. `run_lab("1.10")` runs the motor noise experiment and `run_lab("1.1")` runs the stopping task. Numeric IDs retain their original meaning, so `run_lab(3)` still runs the pendulum.

## 原实验 · Original experiments

以下 24 个原实验保留原编号。例如，旧入口 [`chapter08.m`](chapter08.m) 现在调用教材 1.12 的 [`chapter1_12.m`](chapter1_12.m)。其他对应关系见[实验对照表](docs/experiment-index.md)。

The tables and commands below use the original experiment IDs. Use the [experiment index](docs/experiment-index.md) to find existing materials for each lesson. The 24 original experiments include MATLAB examples and analyses, with racing logs for completed laps, collisions, timeouts and practice runs.

| Experiment ID | Scope | Available materials |
| --- | --- | --- |
| 1.1–1.7 | Linear feedback, state estimation, trajectory optimization and GP-iLQG | MATLAB examples and tests available |
| 1.8 | Receding-horizon control with iLQR and GP-iLQG | MATLAB demo and tests available |
| [2.1](docs/lesson-2.1.md) | PID centreline tracking on RCA2 | [MATLAB](chapter2_01.m), [C++](racing/lesson21/controller.cpp) and [INI comparison](docs/lesson-2.1-comparison.png) available |
| [2.2](docs/lesson-2.2.md) | Steering dynamics, sample period, delay and missed deadlines | [MATLAB experiments](chapter2_02.m) and [C++ / INI timing comparison](docs/lesson-2.2-timing.png) available |
| [2.3](docs/lesson-2.3.md) | Dynamic bicycle, tyre forces and yaw-rate prediction | [MATLAB](chapter2_03.m), [C++ predictors](racing/lesson23/dynamics.hpp) and [INI results](docs/lesson-2.3-dynamics.png) available |
| [2.4](docs/lesson-2.4.md) | Path-error feedback, steering feedforward and TVLQR | [MATLAB](chapter2_04.m), [C++](racing/lesson24/controller.cpp) and [INI results](docs/lesson-2.4-tracking.png) available |
| [2.5](docs/lesson-2.5.md) | Noisy observations, bias and steering effort | [MATLAB experiments](chapter2_05.m) and [INI observations](docs/lesson-2.5-noise.png) |
| [2.6](docs/lesson-2.6.md)–[2.8](docs/lesson-2.8.md) | iLQR, iLQG, [tracking MPC](docs/lesson-2.7.md) and deadlines | [MATLAB solver](+lab/+racing/opt_solve.m) and [C++ controller](racing/advanced/controller.hpp) |
| [2.9](docs/lesson-2.9.md)–[2.11](docs/lesson-2.11.md) | Map-based planning, [braking](docs/lesson-2.10.md) and MPCC | [MATLAB](+lab/+racing/lap_plan.m) and [C++ planner](racing/lesson29/lap_plan.hpp) |
| [2.12](docs/lesson-2.12.md)–[2.14](docs/lesson-2.14.md) | GP-iLQG, GP-MPC, [LMPC](docs/lesson-2.13.md) and their combinations | [Learning from estimated states](racing/advanced/learning.py) and [four-way comparison](docs/lesson-2.14-results.png) |
| [2.15](docs/lesson-2.15.md)–[2.16](docs/lesson-2.16.md) | SAC and held-out surfaces | [Python training](docs/sac-notes.md), [C++ inference](racing/lesson215/policy.hpp) and [nine methods on two surfaces](docs/lesson-2.16-results.png) |

## Run the MATLAB experiments

Open this repository root as the MATLAB Current Folder. The `+` folders are MATLAB namespaces. For example, `+lab/+control/discrete_lqr.m` is called as `lab.control.discrete_lqr`. Leave the folders intact. No path setup is needed.

```matlab
runthis                          % Original six-panel double-integrator demo
[r,fig] = chapter04();           % Inspect one lesson
disp(r.scores)
book = run_lab([3 4]);           % Run a pair and inspect book{3}, book{4}
```

### Racing experiment 2.1 · PID tracking

Run the same steering PID at 1.2 and 2.4 m/s. The animation compares two independent runs on one clock. The three plots use distance along the centreline, so each bend lines up. Press Space to pause, resume or replay. The arrow keys move by one control period.

```matlab
chapter2_01                       % simulate and animate
[r,fig] = chapter2_01('off');      % skip playback
disp(r.summary)
delete(fig)
lab.racing.replay(r)              % replay without simulating again
lab.racing.replay(r,'off','RCA2.mp4')  % optional MPEG-4 export
[ini,fig] = lab.racing.compare_ini();   % verify bundled F1Tenth-INI traces
disp(ini.summary)
lab.racing.replay(ini)                 % inspect real steering vs command
```

The [lesson notes](docs/lesson-2.1.md) explain the rear-axle convention, gain selection and spatial scoring. The [map and centreline](data/RCA2/) come from F1Tenth-INI and include the [upstream license](data/RCA2/LICENSE). This example runs in MATLAB alone. The Chapter 1 batch runner still covers its original eight experiments.

Both ideal runs finish. With the same gains, the INI car hits a wall at 39.47 m at the lower target speed and before scoring begins at the higher speed. For a fresh run in the prepared WSL environment, call `lab.racing.export_case()` in MATLAB, then `wsl.exe -d Ubuntu-24.04 --exec bash racing/lesson21/run.sh compare` in PowerShell from the repository root. The runner verifies both reference traces before starting the simulator. Use `lab.racing.compare_ini('results/lesson-2.1')` to inspect the new runs.

### Racing experiment 2.2 · Steering and timing

Keep the PID gains fixed. First replay the actuator from the recorded steering commands. Then change the control period and see which car reaches the finish. The [lesson](docs/lesson-2.2.md) includes the experiment matrix and WSL reproduction steps.

```matlab
[r,fig] = chapter2_02();           % use the bundled INI records
lab.racing.replay(r.pairs(1))      % 20 vs 40 ms, both at 1.2 m/s
lab.racing.replay(r.pairs(2))      % repeat at 2.4 m/s
disp(r.yaw)                        % measured vs predicted yaw rate
```

### Racing experiment 2.3 · Tyre dynamics

At 0.50 s the wheels point right while the car still turns left. Compare a geometric prediction with two tyre models. The [lesson](docs/lesson-2.3.md) separates prediction on recorded inputs from tracking with each model in the feedback loop.

```matlab
[r,fig] = chapter2_03();                    % bundled INI data
lab.racing.play_dynamics(r,'on','',.50)     % Space to play, arrow keys to step 10 ms
disp(r.yaw)                                 % track yaw-rate RMSE
disp(r.pulses)                              % independent steering reversals
disp(r.closed)                              % frozen PID, four plants
```

### Racing experiment 2.4 · Feedback gains

Can the same gain handle twice the speed? Keep the speed PI and 40 ms clock fixed. [Compare](docs/lesson-2.4.md) a change in feedback, the addition of steering feedforward, and gains designed for the speed and each bend.

```matlab
[r,fig] = chapter2_04();                 % bundled runs, no simulator required
lab.racing.replay(r.pairs(2))            % PID vs TVLQR at 2.4 m/s
lab.racing.replay(r.feedforward(2))      % same gain, without / with feedforward
lab.racing.replay(r.gains(2))            % speed-matched LQR vs TVLQR
disp(r.straight)                         % what the quadratic cost rewards
disp(r.ini)                              % measured results by speed and controller
```

### Racing experiments 2.5–2.16 · Recorded runs

Each experiment opens a results figure. Start with the [racing guide](docs/racing-run.md) for the 16 original racing entry points. Run these examples from the repository root. They use the bundled logs and do not launch the simulator.

```matlab
r = chapter2_05();                        % noisy localization and controller design
r = chapter2_12();                        % refit a GP and test it on a separate lap
disp(r.quality)
r = chapter2_16();                        % first attempt vs matched practice
disp(r.summary)
lab.racing.replay_benchmark(r.pair)       % Space to pause, arrows to step by 40 ms
```

To drive the simulator with a modified controller, follow the [WSL steps](docs/racing-run.md#advanced). Pass `'results/advanced'` as the second argument to experiments 2.6–2.16 to read the resulting logs, for example `r = chapter2_16('on','results/advanced');`. See the notes on [solving a local problem](docs/solver-notes.md), [building a line from the map](docs/planning-notes.md) and [training SAC](docs/sac-notes.md).

## What changes in each original Chapter 1 experiment?

| Run | Question | Compare |
| --- | --- | --- |
| [chapter01](chapter01.m) | How hard should the cart push? | Sampled continuous and discrete LQR, a deadline, feedforward, integral feedback and LQG |
| [chapter02](chapter02.m) | What if only position is measured? | Finite differences, Kalman estimates and a hidden encoder offset |
| [chapter03](chapter03.m) | Can one gain follow the whole swing? | Saturated balance, a fixed upright gain and TVLQR on a pendulum |
| [chapter04](chapter04.m) | Who supplies the reference torque? | iLQR and DDP from the same initial guess |
| [chapter05](chapter05.m) | What if the model has the wrong length? | Nominal cart-pole, length identified from transitions and known plant |
| [chapter06](chapter06.m) | What if stronger commands have more scatter? | Deterministic, additive, calibrated and misspecified iLQG designs, then noisy sensing and EKF |
| [chapter07](chapter07.m) | What can we learn from execution? | GP-iLQG with a known motor law and Extension 1 with learned process covariance |
| [chapter08](chapter08.m) | What does replanning add to feedback? | A fixed policy, a shared deadline and a moving prediction window on the same cart-pole |

Each experiment returns results and a figure. Pass `'off'` to create a hidden figure and call `delete(fig)` after inspecting it. To export all eight plots to a fresh folder, use

```matlab
out = tempname;
book = run_lab(1:8,out);
disp(book{7}.baseline.summary)
disp(book{7}.calibration)
disp(book{8}.summary)
```

States occupy columns. There are N states and N-1 commands. Angles are zero down and pi up. LQR and TVLQR subtract the gain times the error. The iterative solvers store signed gains. Execute an accepted plan with `Ug(k) + Kseq(:,:,k)*(xm-Xg(:,k))` and leave the last feedforward update out.

## Lesson 1.12 · Replanning after a push (original experiment 1.8)

```matlab
chapter1_12                     % 20 N for 0.2 s, 10-step window
chapter1_12('on',0)             % same pole, no push
chapter1_12('on',20,50)         % extend the window from 0.5 to 2.5 s
```

Start with panel C. At 6.05 s, compare the second command predicted at 6.00 s with the first command of the new plan. [The MPC loop](+lab/+cartpole/track_mpc.m) starts each solve at the measured state, keeps the target fixed and applies one command. Each solver also gets a baseline that applies feedback every sample using the original gains. The GP is trained once before evaluation.

In `r = chapter1_12('off')`, `r.runs` has one column per solver and one row per policy. Use `r.runs(3,1).predictions{41}.U` to inspect the moving-window iLQR plan at 6.00 s. The [lesson notes](docs/lesson-1.12.md) explain the score and the two horizons.

## Repeat a comparison

Use matched seeds within one experiment. A physical cost can improve while one component gets worse. Compare the same plant, horizon, information and score. The pendulum tracker charges the correction torque, while the cart-pole charges the whole command. The cart-pole evaluator retains failed trials and leaves their group's mean undefined.

```matlab
[summary,trials] = run_experiments(1:100);
cases = lab.examples.partial_sensing();
[summary2,trials2] = run_experiments(1:100,cases);
```

The cart-pole follows the course GP-iLQG experiment. One training history has four rollouts plus separate validation. The calibrated baseline knows the physical process factor. Extension 1 sees exact state transitions and commands through a callback. It learns a command-dependent process covariance with fixed directions. The sensor trials use prescribed measurement noise. The EKF is an execution option.

```matlab
% Eight policies, 20 full-state trials each, plus the separate sensor trials
[summary,trials,history,b] = lab.cartpole.run_experiments();
disp(b.sensors)
% Replay the recorded policy using the true pole length for drawing
lab.cartpole.play_cartpole(b.demo.X,b.demo.U,0.05,lab.cartpole.test_plant(),b.replay)

% A single unknown-noise fit and the full ten-seed comparison
[h,data] = lab.cartpole.run_extension1(748);
[stats,audit,rows] = lab.cartpole.run_noise_experiments();
```

The batch functions keep results in memory by default. To save a replay and export a silent video, use `out = tempname;`, `lab.cartpole.run_experiments(out);` and `lab.cartpole.export_replay(out);`. The optional export needs an MPEG-4 writer. Use `lab.cartpole.run_noise_experiments(tempname,748,12001:12003)` for a short archived calibration run. Choose a fresh folder because fixed output names are reused.

## Verify

```matlab
checks = runtests('tests');
assert(~any([checks.Failed]))
```

The original experiments were tested with MATLAB R2026a and use the included data. Rebuilding the lap geometry and running the full test suite require Image Processing Toolbox. The optional reference check calls `lqr` and `dlqr` from Control System Toolbox and skips when unavailable. The MATLAB tests include Chapter 1 training and rollout comparisons and Chapter 2 controller, policy and log checks. Fresh INI runs and SAC training use the WSL environment below.

## Local simulation workspace

The optional F1Tenth-INI installation and C++ builds live in a separate `Optimal-Control-Lab-Workspace/` under the projects folder. See the [workspace layout](docs/roadmap.md). Generated MATLAB logs and videos can go in the ignored `results/` folder.
