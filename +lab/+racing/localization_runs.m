function [summary,runs] = localization_runs(folder)
    % LOCALIZATION_RUNS   Audit 3.9 C++ feedback against its actual pose packets.
    if nargin<1 || strlength(string(folder))==0
        root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
        folder = fullfile(root,'data','RCA2','sensing');
    end
    log = readtable(fullfile(folder,'localization.csv'),'TextType','string');
    columns = ["mode","seed","time","x","y","yaw","vx","wheel","xObs","yObs","yawObs",...
        "vxObs","wheelObs","sObs","eyObs","epsiObs","turn","acc","applied","yawNext10","status","scan"];
    assert(isequal(string(log.Properties.VariableNames),columns),'lab:Schema','Expected 2.6 packets and scan flag.')
    modes = ["oracle","odom","pf5","pf25"];
    p = lab.racing.scenario();
    d = lab.racing.noise_design(p);
    hz = [0 0 5 25];
    rows = cell(4,1);
    for i = 1:4
        a = log(log.mode==modes(i),:);
        n = height(a)-1;
        k = (1:n)';
        assert(n>1 && all(a.seed==3901) && all(a.status(k)=="running") && ...
            ismember(a.status(end),["contact","finished","timeout"]) && ...
            max(abs(a.time(k)-(k-1)*p.Ts))<1e-9 && a.time(end)>a.time(n) && ...
            a.time(end)<=n*p.Ts+1e-8 && all(isfinite(a{k,4:20}),'all') && ...
            all(isfinite(a{end,4:8})) && all(isnan(a{end,9:20})) && ...
            all(a.scan(k)==(hz(i)>0 & mod((k-1)*hz(i),25)==0)) && a.scan(end)==0 && ...
            max(abs(a.turn(k)-a.applied(k)))<1e-8,'lab:Packet','Check packet and scanner timestamps.')
        [a,row] = lab.racing.tracking_score(a,p,d);
        runs.(modes(i)) = a;
        e = hypot(a.xObs(k)-a.x(k),a.yObs(k)-a.y(k));
        if i==1
            assert(isequal(a{k,4:8},a{k,9:13}),'lab:Packet','Invalid oracle.')
        end
        row.scanHz = hz(i);
        row.scans = sum(a.scan);
        row.poseCm = 100*rms(e);
        rows{i} = row;
    end
    summary = vertcat(rows{:});
    assert(sum(summary.ticks+1)==height(log),'lab:Packet','Unexpected additional runs.')
end
