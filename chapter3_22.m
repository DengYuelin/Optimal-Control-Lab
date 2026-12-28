function [r,fig] = chapter3_22(visible)
    % CHAPTER3_22   Where will the leader be when we reach the bend?
    % r = chapter3_22(false); disp(r.summary)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    road = lab.racing.traffic_road();
    p = lab.racing.sim1_parameters();
    r.lesson = 22;
    r.t = (0:35)'*p.Ts;
    r.lost = 6;
    r.speed = 1.6;
    r.scene = ["straight" "bend" "blind" "frozen"];
    r.model = ["cv" "lane"];
    r.summary = table;
    start = [90 5.45];
    for k = 1:2
        [tracks,truth] = simulate(road,p,r,start(k),k==2);
        for j = 1:numel(tracks)
            for m = 1:2
                a = score(road,p,r.t,tracks{j},r.model(m),truth);
                caseId = k+j-1;
                r.results(caseId,m) = a;
                idx = (6:10:36)';
                report = table(repmat(r.scene(caseId),4,1),repmat(r.model(m),4,1),...
                    r.t(idx),a.errorM(idx),a.coverage(idx),a.areaM2(idx),...
                    'VariableNames',{'scene','model','horizonS','errorM','coverage','areaM2'});
                r.summary = [r.summary;report];
            end
        end
    end
    if nargout==0, disp(r.summary); end
    fig = [];
    if isequal(visible,false), return; end
    if isequal(visible,true), visible = 'on'; end
    fig = draw(r,visible);
end

function [tracks,truth] = simulate(road,p,r,start,dropout)
    % Each forecast uses a prefix of the same stream. Erase six trailing
    % frames per prefix, not six frames after the chosen forecast origin.
    s = start+(-25:20)'*p.Ts*r.speed;
    leader = lab.racing.traffic_pose(road,s);
    ego = lab.racing.traffic_pose(road,s-2.4);
    prev = [];
    for k = 1:numel(s)
        scan = lab.racing.traffic_scan(road,ego(k,:),leader(k,:));
        prev = lab.racing.traffic_track(road,ego(k,:),scan,prev,p.Ts);
        history(k) = prev; %#ok<AGROW>
    end
    tracks = {history(26:end)};
    for k = 26:numel(s)
        % Only the scorer receives future vehicle poses.
        q = lab.racing.traffic_pose(road,s(k)+r.t*r.speed);
        q(:,1:2) = q(:,1:2)+p.lr*[cos(q(:,3)) sin(q(:,3))];
        truth{k-25} = q; %#ok<AGROW>
    end
    if ~dropout, return; end
    scan.range(:) = NaN;
    blind = repmat(history(1),size(tracks{1}));
    frozen = blind;
    for k = 26:numel(s)
        prior = history(k-r.lost);
        state = prior;
        for j = k-r.lost+1:k
            state = lab.racing.traffic_track(road,ego(j,:),scan,state,p.Ts);
        end
        blind(k-25) = state;
        % Deliberately understate uncertainty. Keep the SAME mean.
        state.P = prior.P;
        state.age = 0;
        frozen(k-25) = state;
    end
    tracks(2:3) = {blind,frozen};
end

function a = score(road,p,t,tracks,model,truth)
    a.tracks = tracks;
    a.distance = zeros(numel(t),numel(tracks));
    a.covered = false(size(a.distance));
    area = a.distance;
    for k = 1:numel(tracks)
        z = lab.racing.traffic_predict(road,tracks(k),t,model);
        q = truth{k};
        delta = q(:,1:2)-z.pose(:,1:2);
        a.distance(:,k) = vecnorm(delta,2,2);
        % Require ALL four corners at the SAME future time inside the box.
        u = cos(z.yaw);
        v = sin(z.yaw);
        c = abs(cos(q(:,3)-z.yaw));
        b = abs(sin(q(:,3)-z.yaw));
        along = abs(delta(:,1).*u+delta(:,2).*v)+.5*(c*p.length+b*p.width);
        across = abs(delta(:,2).*u-delta(:,1).*v)+.5*(b*p.length+c*p.width);
        a.covered(:,k) = along<=z.halfS & across<=z.halfD;
        area(:,k) = 4*z.halfS.*z.halfD;
        if k==ceil(numel(tracks)/2)
            a.example = z;
            a.truth = q;
        end
    end
    a.areaM2 = mean(area,2);
    a.errorM = mean(a.distance,2);
    a.coverage = mean(a.covered,2);
end

function fig = draw(r,visible)
    [fig,ax,c] = lesson_figure(visible,"3.22   One observation, two forecasts",...
        ["A   Bend: boxes at 1 s" "B   Mean centre error" "C   Full-body coverage" ...
         "D   Six misses: boxes at 1 s" "E   Area after dropout" "F   Coverage after dropout"]);
    p = lab.racing.sim1_parameters();
    a = r.results;
    for i = 1:2
        j = 1+3*(i-1);
        q = a(2,1).truth;
        plot(ax(j),q(:,1),q(:,2),'Color',c(3,:),'LineWidth',2.6)
        if i==1
            z = [a(2,1).example a(2,2).example];
            names = ["Actual" "CV" "Lane"];
        else
            z = [a(4,2).example a(3,2).example];
            names = ["Actual" "Frozen" "Grown"];
        end
        k = 26;
        rectangle(ax(j),q(k,1:2),q(k,3),[p.length p.width]/2,c(3,:))
        for m = 1:2
            h = z(m);
            plot(ax(j),h.pose(:,1),h.pose(:,2),'--','Color',c(m,:),'LineWidth',1.8)
            rectangle(ax(j),h.pose(k,1:2),h.yaw(k),[h.halfS(k) h.halfD(k)],c(m,:))
        end
        axis(ax(j),'equal','padded')
        xlabel(ax(j),'x (m)'), ylabel(ax(j),'y (m)')
        legend(ax(j),names,'Location','southoutside','Orientation','horizontal','Box','off')
    end
    for m = 1:2
        plot(ax(2),r.t,a(1,m).errorM,':','Color',c(m,:),'LineWidth',2)
        plot(ax(2),r.t,a(2,m).errorM,'Color',c(m,:),'LineWidth',2)
        plot(ax(3),r.t,100*a(2,m).coverage,'Color',c(m,:),'LineWidth',2)
        plot(ax(5),r.t,a(5-m,2).areaM2,'Color',c(m,:),'LineWidth',2)
        plot(ax(6),r.t,100*a(5-m,2).coverage,'Color',c(m,:),'LineWidth',2)
    end
    legend(ax(2),["CV straight" "CV bend" "Lane straight" "Lane bend"],...
        'Location','northwest','Box','off')
    legend(ax(3),["CV bend" "Lane bend"],'Location','southoutside','Orientation','horizontal','Box','off')
    ylabel(ax(2),'Distance (m)'), ylabel(ax(5),'Lane box (m^2)')
    for k = [2 3 5 6]
        xlim(ax(k),[0 r.t(end)])
        xlabel(ax(k),'Forecast horizon (s)')
        if k==3 || k==6
            ylim(ax(k),[-5 105])
            ylabel(ax(k),'Covered (%)')
        end
        if k>=5
            legend(ax(k),["Frozen" "Grown"],'Location','southoutside','Orientation','horizontal','Box','off')
        end
    end
end

function rectangle(ax,centre,yaw,half,color)
    R = [cos(yaw) -sin(yaw);sin(yaw) cos(yaw)];
    corners = [-1 -1;1 -1;1 1;-1 1;-1 -1].*half;
    xy = centre+corners*R';
    plot(ax,xy(:,1),xy(:,2),'Color',color,'LineWidth',1.5,'HandleVisibility','off')
end
