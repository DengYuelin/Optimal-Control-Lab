function [r,fig] = compare_ini(folder,visible)
    % COMPARE_INI   Recheck the live C++ actions and compare two pairs of runs.
    %   [r,f] = lab.racing.compare_ini();   lab.racing.replay(r)
    %   By default use the two recorded traces packaged with the lesson.
    %   For a new INI run: lab.racing.compare_ini('results/lesson-2.1')
    if nargin<1 || isempty(folder)
        root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
        folder = fullfile(root,'data','RCA2');
    end
    if nargin<2, visible = get(groot,'DefaultFigureVisible'); end
    p = lab.racing.scenario();
    for j = 1:2
        v = p.speeds(j);
        file = fullfile(folder,sprintf('ini-%.1f.csv',v));
        a = lab.racing.read_ini(file,v,p);
        b = lab.racing.rollout(p,v);
        % A car can move backwards along the line. Compare first passages only.
        stop = min(max(a.s),max(b.s));
        start = p.grid(1);
        if stop<start, start = p.s0; end
        grid = (start:0.1:stop)';
        [ea,va] = lab.racing.passages(a,grid);
        [eb,vb] = lab.racing.passages(b,grid);
        a.grid = grid;
        a.errors = ea;
        a.speed = va;
        runs(j) = a; %#ok<AGROW>
        baseline(j) = b; %#ok<AGROW>
        metrics(j,:) = [v,grid(1),grid(end),100*sqrt(mean(eb.^2)),...
            100*sqrt(mean(ea.^2)),mean(vb),mean(va),a.t(end),a.s(end),...
            100*max(abs(a.ey)),sum(a.saturated),numel(a.sample)]; %#ok<AGROW>
    end
    summary = array2table(metrics,'VariableNames',{'targetMps','fromM','toM',...
        'matlabRmsCm','iniRmsCm','matlabMeanMps','iniMeanMps','iniTimeS',...
        'iniLastM','iniPeakCm','saturated','ticks'});
    summary.status = [runs.status]';
    r = struct('p',p,'runs',runs,'matlab',baseline,'summary',summary);
    if nargout==0, disp(summary); end
    fig = comparison(r,visible);
end

function fig = comparison(r,visible)
    fig = figure('Name','2.2  |  MATLAB & INI','Visible',visible,...
        'Color','w','Position',[60 60 1250 850]);
    tl = tiledlayout(fig,3,2,'TileSpacing','compact','Padding','compact');
    font = 'Microsoft YaHei UI';
    title(tl,'同一套 PID 在两种车辆模型中的表现','FontName',font,'FontSize',19)
    blue = [.08 .32 .61]; red = [.82 .24 .09]; green = [0 .45 .39]; grey = [.56 .61 .68];
    for j = 1:2
        a = r.runs(j); b = r.matlab(j); p = r.p;
        ax = nexttile(tl,j);
        hold(ax,'on')
        s = a.grid;
        route = p.s>=p.s0-.2 & p.s<=max(a.s)+.6;
        % Zoom into the run-up if the car never reached the scoring section.
        if j==1, route = p.s>=p.s0-.2 & p.s<=p.grid(end)+.2; end
        plot(ax,p.xy(route,1),p.xy(route,2),'--','Color',grey,'LineWidth',2)
        idx = b.s<=max(p.s(route));
        plot(ax,b.X(idx,1),b.X(idx,2),'Color',blue,'LineWidth',1.4)
        plot(ax,a.X(:,1),a.X(:,2),'Color',red,'LineWidth',1.7)
        plot(ax,a.X(end,1),a.X(end,2),'x','Color',red,'LineWidth',2,'MarkerSize',10)
        axis(ax,'equal')
        axis(ax,'padded')
        xlabel(ax,'x (m)'), ylabel(ax,'y (m)')
        state = a.status;
        if state=="contact", state = "碰墙"; end
        title(ax,sprintf('%.1f m/s    |    INI %s    %.2f s    s = %.2f m',...
            a.vRef,state,a.t(end),a.s(end)))
        if j==1, legend(ax,'中线','MATLAB','INI 后轴轨迹','停止位置','Location','northwest','Box','off'); end

        ax = nexttile(tl,j+2);
        hold(ax,'on')
        plot(ax,b.s,100*b.ey,'Color',blue,'LineWidth',1.7)
        plot(ax,a.s,100*a.ey,'Color',red,'LineWidth',1.6)
        xlim(ax,[p.s0 ceil(max(a.s))])
        if max(a.s)>p.grid(1), xline(ax,p.grid(1),'--','Color',grey); end
        ylabel(ax,'横向偏差 (cm)'), xlabel(ax,'中线弧长 s (m)')
        span = "计分段";
        if s(1)<p.grid(1), span = "仅起步段"; end
        title(ax,sprintf('%s  %.1f–%.1f m    |    RMS  %.2f  /  %.2f cm',...
            span,s(1),s(end),r.summary.matlabRmsCm(j),r.summary.iniRmsCm(j)))
        legend(ax,'MATLAB','INI','Location','northwest','Box','off')

        ax = nexttile(tl,j+4);
        hold(ax,'on')
        stairs(ax,a.t,rad2deg(a.U([1:end end],1)),'Color',red,'LineWidth',1.3)
        plot(ax,a.t,rad2deg(a.actual),'Color',green,'LineWidth',2)
        sat = find(a.saturated,1);
        if isempty(sat), t0 = 0; else, t0 = max(0,a.t(a.sample(sat))-.6); end
        xlim(ax,[t0 min(t0+2.4,a.t(end))]), ylim(ax,[-32 32])
        xlabel(ax,'INI 仿真时间 (s)'), ylabel(ax,'前轮转角 (°)')
        title(ax,sprintf('首次饱和附近    |    全程 %d / %d 拍触及转角限位',...
            sum(a.saturated),numel(a.sample)))
        legend(ax,'C++ 指令','INI 实际轮角','Location','southoutside',...
            'Orientation','horizontal','Box','off')
    end
    set(findall(fig,'-property','FontName'),'FontName',font)
    set(findall(fig,'Type','axes'),'XGrid','on','YGrid','on','GridAlpha',.11,'FontSize',11)
end
