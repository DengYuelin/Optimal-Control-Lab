function [summary,runs] = traffic_ini(source)
    % TRAFFIC_INI   Run six closed loops or verify every command in their logs.
    % Start bash racing/planning/run.sh traffic in WSL before using "live".
    % "bundled" and "local" replay without Python or a running simulator.
    arguments
        source (1,1) string {mustBeMember(source,["bundled","local","live"])} = "bundled"
    end
    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    folder = fullfile(root,'results','traffic');
    file = fullfile(folder,'traffic.csv');
    live = source=="live";
    count = 0;
    if live
        token = strtrim(fileread(fullfile(folder,'ready.txt')));
        assert(~isempty(regexp(token,'^[A-Za-z0-9]+$','once')),'lab:TrafficSession','Invalid session.')
        request = fullfile(folder,[token '-in.csv']);
        response = fullfile(folder,[token '-out.csv']);
    else
        if source=="bundled", file = fullfile(root,'data','RCA2','planning','traffic.csv'); end
        replay = readmatrix(file);
        assert(size(replay,2)==9 && all(isfinite(replay),'all'),'lab:TrafficLog','Bad INI log.')
    end
    scene = ["hard" "hard" "slow" "shift" "shift" "narrow"];
    mode = ["fixed" "guard" "roll" "commit" "roll" "roll"];
    data = cell(numel(scene),1);
    runs = cell(size(data));
    rows = cell(size(data));
    for trial = 1:numel(scene)
        next = 1;
        if live
            samples = zeros(601,9);
        else
            samples = replay(replay(:,1)==trial,:);
            assert(isequal(samples(:,2),(0:size(samples,1)-1)'),'lab:TrafficLog','Missing physics step.')
        end
        err = 0;
        if live, err = NaN; end
        a = lab.racing.traffic_run(scene(trial),mode(trial),2,@step);
        if live
            data{trial} = samples(1:next-1,:);
        else
            assert(next==size(samples,1)+1,'lab:TrafficLog','Unexpected trial length.')
        end
        runs{trial} = a;
        abort = a.ticks.t(a.ticks.action=="abort");
        if isempty(abort), abort = NaN; end
        rows{trial} = table(scene(trial),mode(trial),a.status,a.ticks.action(end),...
            abort(1),a.t(end),min(a.gap),min(a.wall),err,'VariableNames',...
            {'scene','rule','result','action','abortS','endS','gapM','wallM','replayMax'});
    end
    summary = vertcat(rows{:});
    if live
        exchange(2);
        fid = fopen(file,'w');
        assert(fid>=0,'lab:TrafficLog','Cannot write the INI log.')
        cleanup = onCleanup(@() fclose(fid));
        fprintf(fid,'trial,step,xR,yR,psi,v,wheel,steer,appliedAcc\n');
        fprintf(fid,['%d,%d' repmat(',%.17g',1,7) '\n'],vertcat(data{:})');
    end

    function values = step(msg)
        % The INI plant sees only initial conditions and applied commands.
        if msg(1)==0
            n = 1;
            cmd = [0 0];
        else
            n = 4;
            cmd = msg(2:3);
        end
        ii = next:next+n-1;
        if live
            values = reshape(exchange(msg),5,n)';
            samples(ii,:) = [trial*ones(n,1) ii'-1 values repmat(cmd,n,1)];
        else
            assert(ii(end)<=size(samples,1),'lab:TrafficLog','Truncated trial.')
            values = samples(ii,3:7);
            err = max(err,max(abs(samples(ii,8:9)-cmd),[],'all'));
            assert(err<1e-6,'lab:TrafficReplay','Command differs at trial %d, step %d.',trial,next-1)
        end
        next = next+n;
    end

    function payload = exchange(msg)
        count = count+1;
        stream = fopen(request,'w');
        assert(stream>=0,'lab:TrafficSession','Cannot write the request.')
        fprintf(stream,'%.17g ',[count msg]);
        fprintf(stream,'\n');
        fclose(stream);
        timer = tic;
        while toc(timer)<30
            stream = fopen(response,'r');
            if stream>=0
                packet = fscanf(stream,'%f')';
                fclose(stream);
                if ~isempty(packet) && packet(1)==count
                    payload = packet(2:end);
                    assert(~isequal(payload,-999) && all(isfinite(payload)),...
                        'lab:TrafficPlant','INI failed. Inspect the WSL terminal.')
                    return
                end
            end
            pause(.002)
        end
        error('lab:TrafficSession','No response. Restart bash racing/planning/run.sh traffic in WSL.')
    end
end
