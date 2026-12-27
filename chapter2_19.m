function [r,fig] = chapter2_19(visible,folder,advanced)
    % CHAPTER2_19   Freeze, allow 1100 fresh transitions, then test again.
    % r = chapter2_19(); disp(r.summary); lab.racing.replay_benchmark(r.pair)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    root = fullfile(fileparts(mfilename('fullpath')),'data','RCA2');
    if nargin<2, folder = fullfile(root,'acceptance'); end
    if nargin<3, advanced = fullfile(root,'advanced'); end
    r = lab.racing.benchmark(16,advanced);
    speed = readtable(fullfile(folder,'blind_speed.csv'),'TextType','string');
    % Keep the original nine controls and supplement them with the frozen
    % speed teacher of lesson 2.18. Practice episodes stay out of scores.
    r.original = r.summary;
    isPractice = startsWith(speed.stage,"practice");
    r.practice = [r.practice;speed(isPractice,r.practice.Properties.VariableNames)];
    s = speed(~isPractice,:);
    s.group = repmat("speed",height(s),1);
    s.practice = s.prior;
    s.update = repmat("frozen",height(s),1);
    s.updateSec = zeros(height(s),1);
    r.summary = [r.summary;s(:,r.summary.Properties.VariableNames)];
    q = r.summary;
    [group,mu,method] = findgroups(r.practice.mu,r.practice.mode);
    used = splitapply(@sum,r.practice.steps,group);
    contact = splitapply(@sum,double(r.practice.status=="contact"),group);
    attempts = splitapply(@numel,r.practice.steps,group);
    seconds = splitapply(@sum,r.practice.seconds,group);
    r.budget = table(mu,method,used,attempts,contact,seconds);
    [g,stage] = findgroups(q.stage);
    n = splitapply(@numel,q.steps,g);
    finished = splitapply(@sum,double(q.status=="finished"),g);
    hits = splitapply(@sum,double(q.status=="contact"),g);
    r.outcomes = table(stage,n,finished,hits,n-finished-hits,finished./n,...
        'VariableNames',{'stage','n','finished','contact','stopped','finishRate'});
    % Count existing data separately from the 1100 new transitions.
    training = readtable(fullfile(root,'policy','training.csv'));
    pilot = readtable(fullfile(root,'policy','pilot.csv'));
    teacher = readtable(fullfile(root,'guard','targets.csv'));
    r.experience = struct('pilot',pilot.steps(end),'trained',training.steps(end),...
        'validation',sum(training.val_steps),'teacherQueries',50*height(teacher));
    r.adapt = [readtable(fullfile(advanced,'blind1_adaptation.csv'));...
               readtable(fullfile(advanced,'blind2_adaptation.csv'))];
    assert(all(used==1100) && height(r.budget)==20,'Each arm needs exactly 1100 transitions.')
    assert(all(q.practice(q.stage=="first")==0) && all(q.practice(q.stage=="post")==1100))
    assert(all(isnan(q.valid)==(q.status~="finished")),'Only completed laps score a time.')
    % Two observations of the same 10–15 m sector, not a randomized trial
    % of sideslip. Keep entry speeds next to the signed difference in time.
    u = r.slide(r.slide.nominal==.75,:);
    v = r.slide(r.slide.nominal==.55,:);
    assert(isequal(u.mu,v.mu))
    r.matched = table(u.mu,u.entry-v.entry,rad2deg(u.peakBeta-v.peakBeta),...
        u.sector-v.sector,u.lap-v.lap,'VariableNames',...
        {'mu','entryDifference','extraPeakDeg','extraSectorS','extraLapS'});
    if nargout==0
        disp(q(:,["mu","mode","stage","status","valid","practice"]))
        disp(r.outcomes)
        disp(r.matched)
    end
    [fig,ax,c] = lesson_figure(visible,"2.19   Same unseen surface, same new interaction budget",...
        ["A   First visit, then retest at \mu = 0.53" "B   Same protocol at \mu = 0.48" ...
         "C   Same bend, different grip assumptions" "D   Does more sideslip save time?"]);
    labels = ["iLQG","GP-iLQG","MPC","GP-MPC","Speed + MPC","MPCC","GP race","LMPC","Fusion","SAC"];
    methods = ["ilqg","gpilqg","mpc","gpmpc","speed","mpcc","gprace","lmpc","fusion","sac"];
    surfaces = [.53 .48];
    for j = 1:2
        a = ax(j);
        for k = 1:numel(methods)
            rows = q(q.mu==surfaces(j) & q.mode==methods(k),:);
            rows = sortrows(rows,'practice');
            assert(isequal(rows.stage,["first";"post"]) && rows.seed(1)==rows.seed(2))
            for stage = 1:2
                x = rows.valid(stage);
                if rows.status(stage)=="contact", x=39.5;
                elseif isnan(x), x=41; end
                plot(a,x,k+0.15*(2*stage-3),'o','Color',c(stage,:),'MarkerSize',5,...
                    'MarkerFaceColor',c(stage,:))
            end
        end
        yline(a,5.5,':','HandleVisibility','off')
        xline(a,38.5,':','HandleVisibility','off')
        set(a,'YTick',1:10,'YDir','reverse','YTickLabel',labels,...
            'XTick',[30 32 34 36 38 39.5 41],'XTickLabel',["30" "32" "34" "36" "38" "Hit" "Stop"])
        xlim(a,[29 42]), ylim(a,[.4 10.6])
        xlabel(a,'Valid lap time (s) or failed run')
        legend(a,["First" "Retest"],'Location','southoutside','Orientation','horizontal','Box','off')
    end
    for a = {r.loose,r.reserve}
        trace = a{1};
        idx = trace.s>=10 & trace.s<=15;
        plot(ax(3),trace.s(idx),abs(rad2deg(trace.slip(idx))),'LineWidth',1.7)
    end
    yline(ax(3),rad2deg(.18),':','HandleVisibility','off')
    xlabel(ax(3),'Station (m)'), ylabel(ax(3),'Absolute sideslip (deg)')
    legend(ax(3),["Nominal 0.75" "Nominal 0.55"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    bar(ax(4),[u.sector,v.sector],'EdgeColor','none')
    set(ax(4),'XTick',[1 2],'XTickLabel',compose('%.2f',u.mu))
    xlabel(ax(4),'True friction'), ylabel(ax(4),'Time over 10–15 m (s)')
    legend(ax(4),["Nominal 0.75" "Nominal 0.55"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
end
