%% Start here from the LQR-Lab folder
% Change the plant, costs and gains in +lab/+examples/double_integrator.m.
% This script keeps the trajectories available for the Variable Editor.
seed = 748;
[cases,design] = lab.examples.double_integrator();

%% Simulate each comparison with one reproducible realization
% For example, inspect results(4).runs(2).integral for the LQI memory.
% Each controller reacts to its own trajectory under the same random draws.
results = cases;
for j = 1:numel(cases)
    [runs,scores] = lab.compare(cases(j).problem,cases(j).policies,seed);
    results(j).runs = runs;
    results(j).scores = scores;
    fprintf('\n%d. %s\n',j,cases(j).name)
    disp(scores)
end

%% Read the sign convention and the steady force error
K = design.K;                         % u = -K*(x-xgoal)
fprintf('LQR gain [%.4f %.4f], predicted bias offset %.4f m\n',...
    K(1),K(2),design.predictedOffset)
fprintf('Expected random-force cost %.4f. Compare with run_experiments.\n',...
    design.expectedProcessCost)

%% Plot the recorded traces, without drawing new noise
fig = lab.plot_results(results);
% For paired statistics instead of this single trial:
% [summary,trials] = run_experiments(1:100);
