# Optimal Control Lab

[课程目录 · Curriculum](docs/curriculum.md) · [总体规划 · Roadmap](docs/roadmap.md)

This course links optimal control, model learning and autonomous racing. The MATLAB experiments cover Chapter 1 and the first three racing lessons in Chapter 2.

| Lessons | Scope | Status |
| --- | --- | --- |
| 1.1–1.7 | Linear feedback, state estimation, trajectory optimization and GP-iLQG | MATLAB examples and tests available |
| 1.8 | Receding-horizon control with iLQR and GP-iLQG | MATLAB demo and tests available |
| [2.1](docs/lesson-2.1.md) | PID centreline tracking on RCA2 | [MATLAB](chapter2_01.m), [C++](racing/lesson21/controller.cpp) and [INI comparison](docs/lesson-2.1-comparison.png) available |
| [2.2](docs/lesson-2.2.md) | Steering dynamics, sample period, delay and missed deadlines | [MATLAB experiments](chapter2_02.m) and [C++ / INI timing comparison](docs/lesson-2.2-timing.png) available |
| [2.3](docs/lesson-2.3.md) | Dynamic bicycle, tyre forces and yaw-rate prediction | [MATLAB](chapter2_03.m), [C++ predictors](racing/lesson23/dynamics.hpp) and [INI results](docs/lesson-2.3-dynamics.png) available |
| 2.4–2.16 | Autonomous racing, from path feedback to learning control | Curriculum approved, implementation pending |

## Run the MATLAB experiments

Open this repository root as the MATLAB Current Folder. The `+` folders are MATLAB namespaces. For example, `+lab/+control/discrete_lqr.m` is called as `lab.control.discrete_lqr`. Leave the folders intact. No path setup is needed.

```matlab
runthis                          % Start with the double integrator
[r,fig] = chapter04();           % Inspect one lesson
disp(r.scores)
book = run_lab([3 4]);           % Run a pair and inspect book{3}, book{4}
```

### Racing · 2.1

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

### Racing · 2.2

Keep the PID gains fixed. First replay the actuator from the recorded steering commands. Then change the control period and see which car reaches the finish. The [lesson](docs/lesson-2.2.md) includes the experiment matrix and WSL reproduction steps.

```matlab
[r,fig] = chapter2_02();           % use the bundled INI records
lab.racing.replay(r.pairs(1))      % 20 vs 40 ms, both at 1.2 m/s
lab.racing.replay(r.pairs(2))      % repeat at 2.4 m/s
disp(r.yaw)                        % measured vs predicted yaw rate
```

### Racing · 2.3

At 0.50 s the wheels point right while the car still turns left. Compare a geometric prediction with two tyre models. The [lesson](docs/lesson-2.3.md) separates prediction on recorded inputs from tracking with each model in the feedback loop.

```matlab
[r,fig] = chapter2_03();                    % bundled INI data
lab.racing.play_dynamics(r,'on','',.50)     % Space to play, arrow keys to step 10 ms
disp(r.yaw)                                 % track yaw-rate RMSE
disp(r.pulses)                              % independent steering reversals
disp(r.closed)                              % frozen PID, four plants
```

## What changes in each Chapter 1 experiment?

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

## 1.8 · Replanning after a push

```matlab
chapter08                     % 20 N for 0.2 s, 10-step window
chapter08('on',0)             % same pole, no push
chapter08('on',20,50)         % extend the window from 0.5 to 2.5 s
```

Start with panel C. At 6.05 s, compare the second command predicted at 6.00 s with the first command of the new plan. [The MPC loop](+lab/+cartpole/track_mpc.m) starts each solve at the measured state, keeps the target fixed and applies one command. Each solver also gets a baseline that applies feedback every sample using the original gains. The GP is trained once before evaluation.

In `r = chapter08('off')`, `r.runs` has one column per solver and one row per policy. Use `r.runs(3,1).predictions{41}.U` to inspect the moving-window iLQR plan at 6.00 s. The [lesson notes](docs/roadmap.md#lesson-18) explain the score and the two horizons.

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

Tested with MATLAB R2026a. The examples use MATLAB alone. The optional reference check calls `lqr` and `dlqr` from Control System Toolbox and skips when unavailable. The end-to-end tests run actual training and rollout comparisons. No other repository, saved model or data download is required.

## Local simulation workspace

The optional F1Tenth-INI installation and C++ builds live in a separate `Optimal-Control-Lab-Workspace/` under the projects folder. See the [workspace layout](docs/roadmap.md). Generated MATLAB logs and videos can go in the ignored `results/` folder.
