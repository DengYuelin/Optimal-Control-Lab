function [results,fig] = chapter03(visible)
    % CHAPTER03   Where does the upright gain work on a nonlinear swing?
    % Original pendulum experiment. For the cart in lesson 1.3 use chapter1_03.
    if nargin < 1, visible = get(groot,'DefaultFigureVisible'); end
    results = lab.examples.pendulum_tracking();
    sweep = results.balance.sweep;
    tracking = results.tracking;
    t = tracking.problem.tseq;
    ref = tracking.problem.Xref(1,:);
    run = tracking.runs;

    fig = figure('Name','Optimal Control Lab | Pendulum tracking','NumberTitle','off',...
        'Color','w','Visible',visible,'Position',[40 45 1050 680]);
    tile = tiledlayout(fig,2,2,'Padding','compact','TileSpacing','compact');
    navy = [0.09 0.20 0.30];
    teal = [0.00 0.46 0.44];
    rust = [0.77 0.28 0.16];

    %% Balance from rest. Each marker is a separate five-second rollout.
    ax = nexttile(tile);
    semilogy(ax,sweep.offset,sweep.unlimitedError,'-o','Color',navy,'LineWidth',1.4)
    hold(ax,'on')
    semilogy(ax,sweep.offset,sweep.limitedError,'--s','Color',rust,'LineWidth',1.4)
    title(ax,'A   Release from rest')
    xlabel(ax,'Initial distance from upright (rad)')
    ylabel(ax,'Absolute angle error at 5 s (rad)')
    format_axes(ax,["Unlimited","2 N m limit"])

    %% The next three panels use no torque limit.
    ax = nexttile(tile);
    plot(ax,t,ref,'-','Color',navy,'LineWidth',1.8)
    hold(ax,'on')
    plot(ax,t,run(1).X(1,:),'--','Color',rust,'LineWidth',1.7)
    plot(ax,t,run(3).X(1,:),':o','Color',teal,...
        'LineWidth',1.3,'MarkerIndices',1:6:numel(t))
    title(ax,'B   Swing from a perturbed start')
    xlabel(ax,'Time (s)')
    ylabel(ax,'Angle (rad)')
    format_axes(ax,["Reference","Replay","TVLQR"])

    ax = nexttile(tile);
    plot(ax,t,run(2).X(1,:)-ref,'--','Color',navy,'LineWidth',1.7)
    hold(ax,'on')
    plot(ax,t,run(3).X(1,:)-ref,'-','Color',teal,'LineWidth',1.7)
    title(ax,'C   Tracking error')
    xlabel(ax,'Time (s)')
    ylabel(ax,'Angle deviation (rad)')
    format_axes(ax,["Upright LQR","TVLQR"])

    ax = nexttile(tile);
    K = reshape(tracking.Kseq(1,1,:),1,[]);
    plot(ax,t,results.balance.K(1)*ones(size(t)),'--','Color',navy,'LineWidth',1.7)
    hold(ax,'on')
    stairs(ax,t,[K K(end)],'-','Color',teal,'LineWidth',1.7)
    title(ax,'D   Feedback along the reference')
    xlabel(ax,'Time (s)')
    ylabel(ax,'Angle gain (N m/rad)')
    format_axes(ax,["Upright LQR","TVLQR"])
end

function format_axes(ax,names)
    set(ax,'Box','off','TickDir','out','YGrid','on','GridAlpha',0.15)
    legend(ax,names,'Location','southoutside','Orientation','horizontal','Box','off');
end
