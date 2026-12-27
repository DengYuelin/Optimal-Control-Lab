function r = tracking()
    % TRACKING   Lessons 1.5 and 1.7 in the local coordinates of lesson 1.14.
    m = lab.quad.model();
    h = 0.04;
    ref = lab.quad.reference(8,h,m);
    fast = lab.quad.reference(4,h/2,m);  % identical progress grid for the demand test
    H = size(ref.U,2);
    Q = diag([50 50 60 10 10 6 5 5 6 0.2 0.2 0.3]);
    R = 0.5*eye(4);
    Qf = 20*Q;
    % Continuous inverse dynamics samples are not an exact discrete orbit.
    % Stabilize a first pass, then differentiate on the feasible rollout.
    [A,B] = lab.quad.linearize(ref.X(:,1:H),ref.U,h,m);
    firstK = lab.control.finite_lqr(A,B,Q,R,Qf,H);
    [X,U] = lab.quad.rollout(ref.X(:,1),ref,firstK,m);
    nom = struct('X',X,'U',U,'h',h);
    [A,B] = lab.quad.linearize(X(:,1:H),U,h,m);
    K = lab.control.finite_lqr(A,B,Q,R,Qf,H);

    % Same displaced pose and same target for both controllers.
    perturbation = [0.10;-0.16;0.05;0.08;-0.05;0.52;zeros(6,1)];
    start = lab.quad.offset(X(:,1),perturbation);
    [Xt,Ut] = lab.quad.rollout(start,nom,K,m);
    tv = struct('X',Xt,'U',Ut,'h',h);
    % The shared rollout subtracts L*dx. The signed iLQR gain is -L.
    [il,L,history] = lab.quad.improve(tv,nom,m,Q,R,Qf,5);

    policy = ["Nominal";"TVLQR";"iLQR"];
    values = zeros(3,7);
    runs = [nom tv il];
    for i = 1:numel(runs)
        x = runs(i).X;
        e = lab.quad.difference(x,X);
        du = runs(i).U-U;
        J = (sum(e(:,1:H).*(Q*e(:,1:H)),'all')+sum(du.*(R*du),'all')+e(:,end)'*Qf*e(:,end))/2;
        err = vecnorm(x(1:3,:)-ref.X(1:3,:));
        b3 = lab.quad.up(x(4:7,:));
        tilt = atan2(vecnorm(b3(1:2,:)),b3(3,:));
        values(i,:) = [J,sqrt(mean(err.^2)),max(err),norm(x(8:10,end)),...
            rad2deg(max(tilt)),min(runs(i).U,[],'all'),max(runs(i).U,[],'all')];
    end
    summary = [table(policy) array2table(values,'VariableNames',...
        {'J','rmsPosition','peakPosition','endSpeed','peakTiltDeg','minN','maxN'})];
    requested = [ref fast];
    ratings = zeros(2,5);
    for i = 1:2
        a = requested(i);
        ratings(i,:) = [a.t(end),max(vecnorm(a.acc)),max(rad2deg(a.tilt)),...
            min(a.U,[],'all'),max(a.U,[],'all')];
    end
    demands = array2table(ratings,'VariableNames',{'seconds','peakAccel','peakTiltDeg','minN','maxN'});
    demands.pass = demands.peakTiltDeg<=rad2deg(m.maxTilt) & demands.minN>=0 & demands.maxN<=m.fmax;
    r = struct('model',m,'ref',ref,'fast',fast,'runs',runs,'K',K,'L',L,'Kilqr',-L,...
        'history',history,'summary',summary,'demands',demands,'start',start,...
        'Q',Q,'R',R,'Qf',Qf);
end
