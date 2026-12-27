function [r,fig] = chapter1_12(visible,pushN,H)
    % CHAPTER1_12   When does solving again help a feedback controller?
    % H is the MPC lookahead, measured in control intervals.
    % chapter1_12()           20 N push, short MPC looks ahead 10 samples
    % chapter1_12('on',0)     same model mismatch, no external force
    % chapter1_12('on',20,50) extend the moving window to 2.5 seconds
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, pushN = 20; end
    if nargin<3, H = 10; end
    validateattributes(pushN,{'double'},{'scalar','finite','real'})
    validateattributes(H,{'double'},{'scalar','integer','positive','finite'})
    p = lab.cartpole.reference();

    %% Linear check. With the steady-state terminal cost the gain repeats.
    [~,A,B] = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,...
        [0;pi;0;0],0,p.obj_simu,p.dt);
    [K,P] = lab.control.discrete_lqr(A,B,100*eye(4),1);
    gains = lab.control.finite_lqr(A,B,100*eye(4),1,P,H);
    gainError = norm(gains(:,:,1)-K,inf);

    %% One training rollout using the original long-pole experiment. Freeze the GP before any comparisons.
    gp = lab.cartpole.calibration(p.obj_simu,p.dt);
    [~,~,~,~,gp.GP] = lab.cartpole.GP_iLQG(p.Xref',p.Uref,p.maxiter,1,gp);
    gp.stochastic = true;   % same inner solver as Robust_iLQG

    %% Restart the same five seconds of swing-up for all six runs.
    plant = lab.cartpole.test_plant();
    idx = find(p.tseq>=4 & p.tseq<=9);
    t = p.tseq(idx);
    task = struct('Xref',p.Xref(:,idx),'Uref',p.Uref(idx(1:end-1)),...
        'maxiter',p.maxiter,'dt',p.dt);
    steps = numel(t)-1;
    push = zeros(1,steps);
    push(t(1:end-1)>=6 & t(1:end-1)<6.2) = pushN;
    horizons = [0;steps;H];  % fixed feedback, same deadline, moving window
    plans(1) = lab.cartpole.design_policy("iLQR",task);
    plans(2) = lab.cartpole.design_policy("GP-iLQG",task,gp);
    plain = @(h) lab.cartpole.track_mpc(task,plans(1),struct(),h,push,plant);
    learned = @(h) lab.cartpole.track_mpc(task,plans(2),gp,h,push,plant);
    runs = [arrayfun(plain,horizons),arrayfun(learned,horizons)];

    %% Score each execution once, regardless of how often it was planned.
    after = t>=6.2;
    angleRMS = @(trial) sqrt(mean((trial.X(2,after)-task.Xref(2,after)).^2));
    modes = ["Plan once + K(t)";"Replan to 9 s";"H = "+H];
    summary = table(repelem([plans.name]',3),repmat(modes,2,1),[runs.J]',...
        arrayfun(angleRMS,runs(:)),arrayfun(@(trial) max(abs(trial.U)),runs(:)),...
        arrayfun(@(trial) mean(trial.ms),runs(:)),arrayfun(@(trial) max(trial.ms),runs(:)),...
        'VariableNames',{'solver','policy','J','postAngleRMS','peakN','meanMs','maxMs'});
    r = struct('summary',summary,'tseq',t,'Xref',task.Xref,'push',push,...
        'plans',plans,'runs',runs,'gainError',gainError,'GP',gp.GP);
    r.replay = struct('trace',runs(3,1),'plant',plant,'dt',p.dt,...
        'title',"1.12   iLQR MPC | starts at 4 s",'push',push);
    fig = plotComparison(r,visible,modes);
    if nargout==0
        fprintf('Upright LQR vs first MPC gain, infinity norm = %.2g\n',gainError)
        disp(summary)
    end
end

function fig = plotComparison(r,visible,modes)
    fig = figure('Name','1.12 | Receding horizon','Visible',visible,...
        'Color','w','Position',[70 70 1120 690]);
    layout = tiledlayout(fig,2,2,'Padding','compact','TileSpacing','compact');
    title(layout,'1.12   When should we solve again?','FontName','Arial',...
        'Color',[0.09 0.20 0.30],'FontSize',16)
    colors = [0.09 0.20 0.30;0 0.46 0.44;0.78 0.30 0.14];
    colororder(fig,colors)
    t = r.tseq;
    k = find(t>=6,1);
    labels = ["A   ","B   "];
    panels = gobjects(1,2);
    for i = 1:2
        ax = nexttile(layout);
        panels(i) = ax;
        err = @(j) r.runs(j,i).X(2,:)-r.Xref(2,:);
        plot(ax,t,err(1),'--',t,err(2),'-',t,err(3),':','LineWidth',1.7)
        if r.push(k)~=0, xregion(ax,6,6.2,'FaceAlpha',0.10,'HandleVisibility','off'); end
        xlabel('Time (s)'), ylabel('Angle error (rad)')
        title(labels(i)+r.plans(i).name+sprintf('  |  %g N push at 6 s',r.push(k)))
        legend(ax,modes,'Location','southoutside','Orientation','horizontal','Box','off')
    end
    linkaxes(panels,'y')

    % Before and after one new observation, inspect the two force plans.
    ax = nexttile(layout);
    run = r.runs(3,1);
    a = run.predictions{k}.U;
    b = run.predictions{k+1}.U;
    plot(ax,t(k:k+numel(a)-1),a,'--o',t(k+1:k+numel(b)),b,'-o',...
        t(k:k+numel(b)),run.U(k:k+numel(b)),'.-','LineWidth',1.4,'MarkerSize',5)
    xlabel('Time (s)'), ylabel('Command (N)')
    title('C   iLQR MPC  |  Only the first command is applied')
    legend('Plan at 6.00 s','Plan at 6.05 s','Command sent','Location','southoutside',...
        'Orientation','horizontal','Box','off')

    ax = nexttile(layout);
    J = reshape(r.summary.J,3,2);
    bar(ax,100*(J(2:3,:)./J(1,:)-1)','EdgeColor','none')
    colororder(ax,colors(2:3,:))
    xticks(1:2), xticklabels([r.plans.name]), ylabel('Cost change (%)')
    title('D   Executed cost relative to each fixed plan')
    legend(modes(2:3),'Location','southoutside','Orientation','horizontal','Box','off')
    set(findall(fig,'Type','axes'),'Box','off','TickDir','out','YGrid','on','GridAlpha',0.15)
end
