function [obj,p,U0] = pendulum_target()
    % PENDULUM_TARGET   One objective for lessons 1.6 and 1.7.
    % Penalize deviation from upright throughout the swing. The target
    % is a cost center, not a prescribed trajectory from the initial state.
    obj = lab.systems.pendulum();
    p = lab.problem_setup(obj,[0;0],60,diag([5 1]),0.5,diag([300 30]));
    p.Xref(1,:) = pi;
    U0 = zeros(size(p.Uref));
end
