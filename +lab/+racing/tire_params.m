function q = tire_params(p)
    % TIRE_PARAMS   Static axle loads and small-slip slopes of the INI sim1 tyres.
    % sim1_car_parameters.yml gives B,C,D. The experiments override mu to 0.75.
    q.lf = p.L-p.lr;
    q.lr = p.lr;
    q.m = 2.975;
    q.Iz = 0.019527;
    q.mu = 0.75;
    q.dt = p.dt;
    q.minV = 1.0;  % low-speed kinematic start, forward motion only
    q.Fz = q.m*9.81*[q.lr q.lf]/p.L;
    q.limit = q.mu*q.Fz;
    q.C = q.limit.*[9.748*0.8371 5.104*1.767]; % N/rad, per axle
end
