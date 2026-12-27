%% Original six-panel demo. Start the new course with chapter1_01 instead.
% Change the plant and common weights in +lab/+examples/cart_setup.m.
% This script keeps the trajectories available for the Variable Editor.
[results,fig,design,cases] = chapter01();

%% Inspect each paired rollout at seed 748
% For example, inspect results(4).runs(2).integral for the LQI memory.
for j = 1:numel(cases)
    fprintf('\n%d. %s\n',j,cases(j).name)
    disp(results(j).scores)
end

%% Read the sign convention and the steady force error
K = design.K;                         % u = -K*(x-xgoal)
fprintf('LQR gain [%.4f %.4f], predicted bias offset %.4f m\n',...
    K(1),K(2),design.predictedOffset)
fprintf('Expected random-force cost %.4f. Compare with run_experiments.\n',...
    design.expectedProcessCost)

%% Collect paired statistics
% For paired statistics instead of this single trial:
% [summary,trials] = run_experiments(1:100);
