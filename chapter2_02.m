function [r,fig] = chapter2_02(visible,folder)
    % CHAPTER2_02   Check the WSL port before comparing closed loops.
    % [r,fig] = chapter2_02('off'); disp(r.port); lab.racing.replay(r)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = fullfile(fileparts(mfilename('fullpath')),'data','RCA2'); end
    p = lab.racing.scenario();
    port = zeros(2,10);
    for j = 1:2
        v = p.speeds(j);
        a = lab.racing.rollout(p,v);
        ref = [a.samples{:,6:10},lab.racing.pid_memory(a,p)];
        cpp = readmatrix(fullfile(folder,sprintf('port-%.1f.csv',v)));
        assert(isequal(size(cpp),[height(a.samples),9]) && all(isfinite(cpp),'all') ...
            && max(abs(cpp(:,1)-a.samples.t_s))<1e-9,'lab:PortLog','Missing or misaligned PID samples.')
        gap = abs(ref-cpp(:,2:end));
        [k,col] = find(gap>1e-6,1);
        assert(isempty(k),'lab:PortMismatch','Replay failed at row %d, channel %d.',k,col)
        port(j,:) = [v,height(a.samples),max(gap,[],1)];
    end
    [r,fig] = lab.racing.compare_ini(folder,visible);
    r.experiment = 1;
    r.lesson = 2;
    r.port = array2table(port,'VariableNames',{'speed','ticks','station','lateral',...
        'heading','steer','accel','lateralIntegral','speedIntegral','previousError'});
    fig.Name = '2.2  |  MATLAB and C++';
    if nargout==0, disp(r.port); disp(r.summary); end
end
