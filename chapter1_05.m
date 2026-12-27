function [r,fig] = chapter1_05(visible,offset)
    % CHAPTER1_05   Track a prescribed swing, then limit the motor torque.
    % [r,fig] = chapter1_05('off',0.05); lab.examples.replay_pendulum(r)
    if nargin < 1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin < 2, offset = 0.05; end
    r = lab.examples.pendulum_tracking(offset);
    p = r.tracking.problem;
    t = p.tseq;
    ref = p.Xref(1,:);
    x = r.tracking.runs;
    r.tracking.scores.correctionRMS = arrayfun(@(a) sqrt(mean((a.U-p.Uref).^2)),x).';

    %% Keep the original feedforward and gains. Clip inside the rollout.
    caps = [Inf;8;6];
    values = zeros(numel(caps),5);
    angles = zeros(numel(caps),numel(t));
    for i = 1:numel(caps)
        cap = caps(i);
        limited = p;
        clip = @(u) min(max(u,-cap),cap);
        limited.step = @(x,u) p.step(x,clip(u));
        [X,U] = lab.execute_policy(limited,r.tracking.policies(3));
        applied = clip(U);
        r.limited(i) = struct('cap',cap,'X',X,'U',U,'applied',applied);
        angles(i,:) = X(1,:);
        e = X(1,:)-ref;
        values(i,:) = [nnz(applied~=U),max(abs(U)),max(abs(e)),abs(e(end)),abs(X(2,end))];
    end
    r.summary = [table(caps,'VariableNames',{'limit'}) array2table(values,...
        'VariableNames',{'clippedSteps','peakRequest','maxAngleError','endAngleError','endSpeed'})];
    names = ["Unlimited" "8 N m" "6 N m"];
    r.replay = struct('t',t,'theta',[ref;angles],'labels',["Reference" names]);
    if nargout==0
        disp(r.tracking.scores)
        disp(r.summary)
    end

    [fig,ax,c] = lesson_figure(visible,"1.5   Following a prescribed swing",...
        ["A   One feedforward sequence" "B   Same start, two feedback laws" ...
         "C   Where does the gain change?" "D   Keep the gains, cap the motor" ...
         "E   What reaches the joint?" "F   Release near the top, no swing"]);
    lesson_lines(ax(1),t,[x(1).X(1,:);x(3).X(1,:);ref],...
        ["Replay" "TVLQR" "Reference"],"Angle (rad)");
    lesson_lines(ax(2),t,[x(2).X(1,:);x(3).X(1,:)]-ref,...
        [x(2:3).name],"Angle error (rad)");
    gain = reshape(r.tracking.Kseq(1,1,:),1,[]);
    lesson_lines(ax(3),t,[r.balance.K(1)*ones(size(gain));gain],...
        [x(2:3).name],"Angle gain (N m/rad)");
    lesson_lines(ax(4),t,angles,names,"Angle (rad)");
    lesson_lines(ax(5),t,[r.limited(2).U;r.limited(2).applied],...
        ["Requested" "Applied, 8 N m"],"Torque (N m)");
    s = r.balance.sweep;
    plot(ax(6),s.offset,s.limitedError,'--o','Color',c(1,:),'LineWidth',1.4,'MarkerSize',4)
    plot(ax(6),s.offset,s.unlimitedError,'-s','Color',c(2,:),'LineWidth',1.4,'MarkerSize',4)
    set(ax(6),'YScale','log')
    xlabel(ax(6),'Initial offset from upright (rad)')
    ylabel(ax(6),'Absolute error at 5 s (rad)')
    legend(ax(6),["2 N m" "Unlimited"],'Location','southoutside',...
        'Orientation','horizontal','Box','off','FontSize',9)
end
