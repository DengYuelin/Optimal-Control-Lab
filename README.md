# Optimal Control Lab

[课程目录 · Curriculum](docs/curriculum.md) · [总体规划 · Roadmap](docs/roadmap.md)

This course links optimal control, model learning and autonomous racing. The two chapters have 24 lessons. The MATLAB experiments cover all eight lessons in Chapter 1.

| Lessons | Scope | Status |
| --- | --- | --- |
| 1.1–1.7 | Linear feedback, state estimation, trajectory optimization and GP-iLQG | MATLAB examples and tests available |
| 1.8 | Receding-horizon control with iLQR and GP-iLQG | MATLAB demo and tests available |
| 2.1–2.16 | Autonomous racing, from PID to learning control | Curriculum approved, implementation pending |

## Run the MATLAB experiments

Open this repository root as the MATLAB Current Folder. The `+` folders are MATLAB namespaces. For example, `+lab/+control/discrete_lqr.m` is called as `lab.control.discrete_lqr`. Leave the folders intact. No path setup is needed.

```matlab
runthis                          % Start with the double integrator
[r,fig] = chapter04();           % Inspect one lesson
disp(r.scores)
book = run_lab([3 4]);           % Run a pair and inspect book{3}, book{4}
```

## What changes in each experiment?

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

Keep project-specific simulator checkouts and installations in `.local/simulators/` under this repository. Use `.local/envs/` for environments, `.local/build/` for builds and `.local/runs/` for logs, checkpoints and replays. These directories are ignored by Git. Create them as needed on a fresh checkout. Keep reproducible course sources and configuration outside `.local/`.
