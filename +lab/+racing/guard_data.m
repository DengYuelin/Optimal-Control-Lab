function r = guard_data(lesson,folder)
    % GUARD_DATA   Reconcile issued and applied actions on one 40 ms clock.
    %   Retain the final observation for scoring. It has no decision attached.
    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    data = fullfile(root,'data','RCA2');
    r.lesson = lesson;
    if nargin<2 || isempty(folder), folder = fullfile(data,'guard'); end
    switch lesson
        case 11
            name = "faults"; route = "section"; selection = [1 2];
            ids = ["clean" "fault"]; labels = ["正常" "注入故障"];
            r.original = lab.racing.benchmark(8,fullfile(data,'advanced'));
        case 12
            name = "safety"; route = "lap"; selection = [3 4];
            ids = ["safe00" "safe01" "safe10" "safe11" "handoff"];
            labels = ["延迟 + 限幅" "延迟 + 过滤"];
        case 18
            name = "hybrid"; route = "lap"; selection = [1 3];
            ids = ["fixed0" "fixed1" "distilled0" "distilled1" "direct0" "direct1"];
            labels = ["固定速度参考" "策略给速度"];
        otherwise
            error("lab:guard:lesson","Expected 11, 12 or 18.")
    end
    loadTable = @(id) readtable(fullfile(folder,id+".csv"),'TextType','string');
    r.summary = loadTable(name);
    assert(isequal(r.summary.id,ids'),"Unexpected trial names or order.")
    r.route = readmatrix(fullfile(data,'advanced',route+".csv"));
    r.runs = cell(size(ids));
    for k = 1:numel(ids)
        a = loadTable(ids(k));
        b = r.summary(k,:);
        assert(height(a)==b.steps+1 && a.reason(end)=="terminal" && ...
            abs(a.t(end)-b.seconds)<1e-8 && all(diff(a.t)>0),"Incomplete trace.")
        a.late = double(a.measured==1 | a.forced==1);
        u = a{1:end-1,{'sent','brake'}};
        if b.queued, u = [0 0; u(1:end-1,:)]; end
        assert(all(isfinite(u),'all') && isequal(u,a{1:end-1,{'appliedSteer','appliedAcc'}}),...
            "The actuator did not receive the expected command.")
        assert(abs(min(a.clearance)-b.minClearance)<1e-7 && ...
            abs(min(a.hTrue)-b.minReserve)<1e-7,"Scores disagree with the truth trace.")
        r.runs{k} = a;
    end
    r.pair.lesson = "2."+lesson;
    r.pair.runs = r.runs(selection);
    r.pair.labels = labels;
    r.pair.status = r.summary.status(selection);
    r.pair.route = r.route;
    switch lesson
        case 11
            a = r.runs{2};
            r.events = a(a.discard==1 | a.reason=="recover",...
                {'tick','t','reason','warm','us','updateNorm','steer','sent','acc','brake'});
            r.shortest = .04*a.vh(a.gate>0)-3*.04^2;
            r.replay = loadTable("replay");
        case 12
            r.audit = checkBarrier(r.route,r.runs{4});
        case 18
            r.targets = loadTable("targets");
            r.weights = readmatrix(fullfile(folder,'speed.csv'))';
            % Reconstruct the regression and speed lookup independently.
            s = r.route(1:end-1,1) + [0 .3 .6 1 1.6 2.4];
            road = lab.racing.opt_at(r.route,s(:),true);
            kappa = reshape(abs(road(:,5)),size(s));
            X = [ones(size(s,1),1) kappa kappa.^2];
            R = .1*diag([0 ones(1,12)]);
            r.fit = (X'*X + R)\(X'*r.targets.teacher);
            r.speed = min(3.6,max(1.15,X*r.weights));
            r.fitRmse = sqrt(mean((r.speed-r.targets.teacher).^2));
            if isfile(fullfile(folder,'delta.csv'))
                r.residual = lab.racing.guard_residual(folder,r.route);
            end
    end
end

function report = checkBarrier(route,a)
    % Reconstruct the queued state. Ignore rejected requests and the
    % terminal state. A takeover can override the ordinary projection.
    a = a(a.discard==0,:);
    x = lab.racing.opt_step(route,[a.sh a.yh a.ph a.vh a.dh],...
        [a.appliedSteer a.appliedAcc],struct('loop',true));
    gap = .2*(1:12);
    s = x(:,1)+gap;
    road = lab.racing.opt_at(route,s(:),true);
    kappa = reshape(abs(road(:,5)),size(s));
    cap2 = min(3.7^2,max(1.21,2.6./max(.01,kappa)));
    B = min(gap+cap2/7,[],2);
    v = max(0,x(:,4));
    h = B-v.^2/7;
    % C++ uses bisection. Here solve the quadratic for the upper root
    % in nonnegative next speed, then translate to acceleration.
    dt = .04;
    budget = B-.35*h;
    c = budget-.5*dt*v;
    vmax = sqrt((7*dt/4)^2+7*max(0,c))-7*dt/4;
    upper = min(6,(vmax-v)/dt);
    upper(c<0 | upper < -6) = -inf;
    regular = a.takeover==0;
    vn = max(0,v+dt*a.brake);
    slack = budget-.5*dt*(v+vn)-vn.^2/7;
    report = table(a.tick,h,a.hPred,upper,a.upper,regular,slack,...
        a.brake-min(upper,max(-6,a.acc)),...
        'VariableNames',{'tick','h','hCpp','upper','upperCpp','regular','slack','error'});
end
