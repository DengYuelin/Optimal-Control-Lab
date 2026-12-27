function a = read_ini(file,v,p,timing,schedule)
    % READ_INI   Re-evaluate the controller from recorded pose and speed only.
    if nargin<5, schedule = []; end
    if nargin<4
        timing = struct('periodMs',p.Ts*1000,'delayMs',0,'missAt',inf);
    end
    p.Ts = timing.periodMs/1000;
    data = readtable(file,'TextType','string');
    a.t = data.t_s;
    a.status = data.status(end);
    n = height(data);
    stride = round(p.Ts/p.dt);
    assert(n>1 && all(data.status(1:end-1)=="running") && ...
        ismember(a.status,["finished","contact","timeout"]),'Incomplete INI log')
    assert(max(abs(a.t-(0:n-1)'*p.dt))<1e-9,'Inconsistent physics clock')
    a.vRef = v;
    a.sample = (1:stride:n-1)';
    a.cg = [data.xCG_m data.yCG_m];
    a.X = [a.cg-p.lr*[cos(data.yaw_rad) sin(data.yaw_rad)] data.yaw_rad data.vx_mps];
    a.U = [data.delta_rad(1:end-1) data.a_mps2(1:end-1)];
    a.actual = data.actual_rad;
    assert(all(isfinite([a.X(:);a.U(:);a.actual])),'Non-finite INI observations or actions')
    assert(norm(a.X(1,:)-p.x0,inf)<1e-6,'Unexpected initial pose')
    a.s = data.s_m;
    a.ey = data.ey_m;
    a.epsi = data.epsi_rad;
    a.saturated = ismember(a.U(a.sample,1),p.steer);
    % Reverse replay: recompute every command from INI observations in MATLAB.
    previous = p.first;
    memory = [];
    err = zeros(n,5);
    footprint = false(n,1);
    for k = 1:n
        [s,e,h,previous] = lab.racing.project(a.X(k,:),p,previous);
        if ~isempty(schedule), h = lab.racing.heading_error(s,a.X(k,3),p,previous); end
        err(k,1:3) = [s-a.s(k),e-a.ey(k),h-a.epsi(k)];
        footprint(k) = lab.racing.hitWall(a.X(k,:),p);
        if k==n, break; end
        if mod(k-1,stride)==0
            [u,memory] = lab.racing.controller(e,a.X(k,4),v,p,memory);
            if ~isempty(schedule)
                u(1) = lab.racing.track_step(schedule,s,e,h,a.actual(k),p);
            end
        end
        err(k,4:5) = u-a.U(k,:);
    end
    a.maxDiff = max(abs(err),[],1);
    assert(all(isfinite(err) & abs(err)<=1e-6,'all'),...
        'INI trace does not reproduce in MATLAB. Check units, gains and path.')
    a.bodyContact = a.t(find(footprint,1));

    % Verify the downstream scheduler independently of the simulator runner.
    a.applied = a.U;
    a.callUs = [];
    a.missed = [];
    if ismember('applied_rad',data.Properties.VariableNames)
        a.applied = [data.applied_rad(1:end-1) data.applied_mps2(1:end-1)];
        a.callUs = data.call_us(a.sample);
        assert(all(isfinite(a.callUs)) && isequal(find(isfinite(data.call_us)),a.sample),...
            'Observed call times do not match the requested sample period.')
        a.missed = a.sample(find(a.s(a.sample)>=timing.missAt,1));
        assert(isequal(find(data.late(:))',a.missed(:)'),'Unexpected deadline event')
    end
    sent = a.U;
    if ~isempty(a.missed)
        j = a.missed;
        sent(j:min(j+stride-1,n-1),:) = repmat(sent(j-1,:),min(stride,n-j),1);
    end
    lag = round(timing.delayMs/1000/p.dt);
    expected = [zeros(lag,2);sent];
    assert(max(abs(a.applied-expected(1:n-1,:)),[],'all')<1e-10,...
        'Command queue or hold differs from the specified schedule.')
end
