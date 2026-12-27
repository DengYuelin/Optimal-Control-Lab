function [results,fig] = chapter05(visible)
    % CHAPTER05   Can one scalar parameter explain the cart-pole mismatch?
    if nargin<1, visible=get(groot,'DefaultFigureVisible'); end
    p = lab.cartpole.reference();

    % Original experiment 1.5. Lesson 1.9 also tests the integration step.
    results = cartpole_identification(p);
    open = results.open;
    training = results.training;
    curve = results.curve;
    lhat = results.lhat;
    runs = results.runs;
    summary = results.summary;

    %% Where does the error enter?
    fig = figure('Name','Cart-pole length','Visible',visible,'Color','w',...
        'Position',[90 90 1050 640]);
    layout = tiledlayout(fig,2,2,'Padding','compact','TileSpacing','compact');
    colororder(fig,[0.09 0.20 0.30;0.77 0.28 0.16;0 0.46 0.44])
    ax = nexttile(layout);
    plot(ax,p.tseq,p.Xref(2,:),'-',p.tseq,open.X(2,:),'--',...
        p.tseq,training.X(2,:),':','LineWidth',1.7)
    xlabel('Time (s)'), ylabel('Angle (rad)'), title('A   Reference and execution')
    legend('Reference','Open loop','Nominal iLQR','Location','southoutside',...
        'Orientation','horizontal','Box','off')
    ax = nexttile(layout);
    plot(ax,curve.length,curve.loss,'LineWidth',1.6)
    xline(lhat,'--',sprintf('Fit %.4f m',lhat),'LabelOrientation','horizontal')
    xlabel('Candidate length (m)'), ylabel('Mean squared residual')
    title('B   One-step prediction error')
    ax = nexttile(layout);
    plot(ax,p.tseq,training.X(2,:)-p.Xref(2,:),'--','LineWidth',1.6)
    hold(ax,'on')
    plot(ax,p.tseq,runs(2).X(2,:)-p.Xref(2,:),'Color',[0 0.46 0.44],'LineWidth',1.6)
    xlabel('Time (s)'), ylabel('Angle error (rad)')
    legend('Nominal','Identified','Location','southoutside','Orientation','horizontal','Box','off')
    title('C   Replan with the fitted length')
    ax = nexttile(layout);
    bar(ax,summary.meanJ,'FaceColor',[0 0.46 0.44],'EdgeColor','none')
    xticks(1:3), xticklabels(summary.policy), ylabel('Executed cost J')
    title('D   Frozen policies on the same plant')
    set(findall(fig,'Type','axes'),'Box','off','TickDir','out','YGrid','on','GridAlpha',0.15)
    if nargout==0, disp(summary); end
end
