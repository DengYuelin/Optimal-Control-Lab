function r = trace(plan,p,opts,seed)
    % TRACE   Execute a frozen policy once. Keep the command and truth distinct.
    if nargin<3, opts = struct; end
    if nargin<4, seed = 1701; end
    old = rng;
    restore = onCleanup(@() rng(old));
    rng(seed,'twister')
    [X,U,Z,Xfbk,kick] = lab.cartpole.execute_policy(plan.X,plan.U,plan.K,...
        p.obj_simu,p.dt,opts);
    J = lab.cartpole.getCost(X,U,100*eye(4),1,size(p.Xref,2),p.Xref);
    r = struct('name',plan.name,'X',X,'U',U,'Z',Z,'Xfbk',Xfbk,...
        'kick',kick,'J',J,'seed',seed);
end
