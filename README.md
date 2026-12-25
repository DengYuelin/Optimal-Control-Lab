# LQR-Lab

Run paired MATLAB experiments on a double integrator. Open this repository root as the MATLAB Current Folder.

```matlab
runthis
[summary,trials] = run_experiments(1:100);
checks = runtests('tests');
assert(~any([checks.Failed]))
```

Tested with MATLAB R2026a. The examples use MATLAB alone. The optional reference test compares against `lqr` and `dlqr` from Control System Toolbox and is skipped when unavailable.

- [runthis.m](runthis.m) plots one seeded run. Look in `results(j).runs` for states, measurements, feedback estimates and applied forces.
- [Double integrator](+lab/+examples/double_integrator.m) sets up regulation, a deadline, trajectory tracking, a persistent push, random forces and noisy sensing.
- [run_experiments.m](run_experiments.m) returns tables without opening figures or writing files. Compare policies within one experiment. The cost of tracking uses deviations from the reference force. The effort columns use absolute commanded forces.

To rerun just the sensor experiment with different measurement noise, change `sensors.sensorStd` in the example so the Kalman model is rebuilt, then run

```matlab
[cases,design] = lab.examples.double_integrator();
[summary,trials] = run_experiments(101:120,cases(6));
disp(summary)
```

For one custom rollout use `lab.problem_setup`, `lab.feedback` and `lab.compare`. No global path setup is needed.
