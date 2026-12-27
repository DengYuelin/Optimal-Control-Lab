function [r,fig] = chapter2_03(visible,folder,exchangeFolder)
    % CHAPTER2_03   Four clocks: physics, packet exchange, control and delay.
    % [r,fig] = chapter2_03('off'); disp(r.physics); disp(r.exchange)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = ''; end
    if nargin<3, exchangeFolder = fullfile(fileparts(mfilename('fullpath')),'data','RCA2'); end
    [r,fig] = experiment2_02(visible,folder);
    % The vehicle in INI holds its 10 ms step. Vary only the integrator
    % inside the classroom bicycle with an explicit servo rate equation.
    item = r.cases([r.cases.id]=="servo");
    rows = cell(8,1);
    k = 0;
    for v = r.p.speeds
        for h = [20 10 5 2.5]
            p = r.p;
            p.dt = h/1000;
            a = lab.racing.rollout(p,v,item);
            k = k+1;
            rows{k} = table(v,h,a.status,a.t(end),a.s(end),...
                'VariableNames',{'target','stepMs','status','seconds','stopM'});
        end
    end
    r.physics = vertcat(rows{:});
    r.exchange = readtable(fullfile(exchangeFolder,'exchange.csv'),'TextType','string');
    assert(height(r.exchange)==8 && ...
        isequal(sortrows(r.exchange{:,1:2}),[repelem([10;20;30;50],2),repmat(r.p.speeds',4,1)]),...
        'lab:Exchange','Expected four exchange periods at both speeds.')
    r.packets = cell(height(r.exchange),1);
    for i = 1:height(r.exchange)
        period = r.exchange.exchangeMs(i);
        v = r.exchange.target(i);
        trace = readtable(fullfile(exchangeFolder,sprintf('exchange-%d-%.1f.csv',period,v)));
        j = (0:height(trace)-1)';
        exchange = j-mod(j,period/10);
        source = exchange-mod(exchange,4);
        assert(isequal(trace.tick>0,mod(j,4)==0) && ...
            max(abs(trace.t-j*.01))<1e-8 && abs(height(trace)*.01-r.exchange.seconds(i))<1e-8 && ...
            max(abs(trace.observationAge-(j-exchange)*.01))<1e-8 && ...
            max(abs(trace.commandAge-(j-source)*.01))<1e-8 && ...
            abs(1000*max(trace.observationAge(trace.tick>0))-r.exchange.oldestObsMs(i))<1e-6 && ...
            abs(1000*max(trace.commandAge)-r.exchange.oldestCmdMs(i))<1e-6 && ...
            max(abs(trace.sent-trace.requested(1+source)))<1e-8,...
            'lab:Exchange','Packet chronology disagrees.')
        r.packets{i} = trace;
    end
    if nargout==0, disp(r.physics); disp(r.exchange); disp(r.ini); end
end
