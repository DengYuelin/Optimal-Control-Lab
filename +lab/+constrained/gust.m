function r = gust()
    % GUST   Allow slightly more time than in the 1.16 stress test.
    % This leaves control authority to reject a short, unannounced gust.
    r.p = lab.constrained.problem(4.6);
    r.plan = lab.constrained.sqp(r.p,r.p.Uref,14);
    assert(r.plan.stop=="converged",'Check nominal preparation before flight.')
    r.H = 15;
    t = r.p.tseq(1:end-1);
    r.wind = -2*(t>=1.2 & t<1.5);
end
