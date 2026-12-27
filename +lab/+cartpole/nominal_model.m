function [obj_simu,dt,T] = nominal_model()
    % NOMINAL_MODEL   All the physics the planner is allowed to know.
    % Keep the plant parameters in the experiment, outside the optimizer.
    obj_simu.mc = 1;
    obj_simu.mp = 1;
    obj_simu.g = 1;
    obj_simu.l = 1;
    obj_simu.m = 4; % state dimension
    obj_simu.n = 1; % one force
    dt = 0.05;
    T = 20;
end
