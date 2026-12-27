function p = problem(seconds,drag)
    % PROBLEM   A timed lateral slice of the lesson 1.15 flight corridor.
    % Prescribe x and z. Constrain y at the matching progress, not the
    % distance to an arbitrary point on the path. Both end targets are at rest.
    if nargin<1, seconds = 3.8; end
    if nargin<2, drag = 0.25; end
    h = 0.1;
    n = round(seconds/h);
    assert(n>=2 && abs(n*h-seconds)<1e-10,'Choose a multiple of 0.1 s.')
    tau = (0:n)/n;
    s = 10*tau.^3-15*tau.^4+6*tau.^5;
    ds = 30*tau.^2.*(1-tau).^2/seconds;
    [xyz,dp] = lab.flight.path(s);
    p.dt = h;
    p.tseq = h*(0:n);
    p.xyz = xyz;
    p.Xref = [xyz(2,:);dp(2,:).*ds];
    p.x0 = p.Xref(:,1);
    p.Uref = zeros(1,n);
    p.Q = diag([45 1]);
    p.R = 1;
    p.Qf = diag([1200 250]);
    p.width = 0.35;
    p.limit = 4.5;
    p.drag = drag;
    p.step = @(x,u) lab.constrained.step(x,u,h,drag);
end
