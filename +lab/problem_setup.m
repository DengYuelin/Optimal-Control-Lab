function p = problem_setup(obj,x0,H,Q,R,Qf)
    % PROBLEM_SETUP   A sampled experiment starts with H+1 state samples.
    % obj.step(x,applied) can be any discrete plant, including a nonlinear
    % one. Columns are time samples. The default reference is rest at zero.
    validateattributes(H,{'double'},{'scalar','positive','integer','finite'});
    validateattributes(x0,{'double'},{'real','finite','column','nonempty'});
    nx = numel(x0);
    nu = size(R,1);
    validateattributes(Q,{'double'},{'size',[nx nx],'real','finite'});
    validateattributes(Qf,{'double'},{'size',[nx nx],'real','finite'});
    validateattributes(R,{'double'},{'size',[nu nu],'real','finite','nonempty'});
    p.step = obj.step;
    p.dt = obj.dt;
    p.tseq = (0:H)*obj.dt;
    p.x0 = x0;
    p.Xref = zeros(nx,H+1);
    p.Uref = zeros(nu,H);
    p.Q = Q;
    p.R = R;
    p.Qf = Qf;
    % These fields belong to the experiment, never to the controller.
    p.bias = zeros(nu,H);
    p.forceStd = zeros(nu,1);
    p.Hsensor = eye(nx);
    p.sensorBias = zeros(nx,1);
    p.sensorStd = zeros(nx,1);
end
