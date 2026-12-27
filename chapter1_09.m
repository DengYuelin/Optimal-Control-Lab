function [r,fig] = chapter1_09(visible)
    % CHAPTER1_09   Separate integration error from pole-length error.
    % [r,fig] = chapter1_09('off'); disp(r.resolution.summary)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    p = lab.cartpole.reference();
    r = cartpole_identification(p);
    r.resolution = lab.examples.cartpole_length(p);
    r.replay = struct('trace',r.runs(2),'dt',p.dt,'plant',lab.cartpole.test_plant(),...
        'title',"1.9   Feedback after fitting the length");
    d = r.resolution;
    s = d.summary;
    if nargout==0
        disp(s)
        fprintf('Length from fine record %.9f m, matched solver %.9f m\n',d.lhat,r.lhat)
        disp(r.summary)
    end

    [fig,ax,c] = lesson_figure(visible,"1.9   Wrong pole length or a coarse integration step?",...
        ["A   Same record, two assumed lengths" "B   Fit a separate closed-loop record" ...
         "C   Replan against the same reference" "D   One score for each executed policy"]);
    plot(ax(1),s.substeps,s.nominalOmegaRMSE,'--o','Color',c(1,:),'LineWidth',1.6)
    plot(ax(1),s.substeps,s.knownOmegaRMSE,'-o','Color',c(2,:),'LineWidth',1.6)
    set(ax(1),'XScale','log','YScale','log','XTick',s.substeps,'YMinorGrid','off')
    xlim(ax(1),[0.9 9])
    ylim(ax(1),'padded')
    xlabel(ax(1),'RK4 substeps per 50 ms')
    ylabel(ax(1),'One-step angular speed RMSE (rad/s)')
    legend(ax(1),["Nominal length" "Known length"],'Location','southoutside',...
        'Orientation','horizontal','Box','off')
    plot(ax(2),r.curve.length,r.curve.loss,'Color',c(3,:),'LineWidth',1.7)
    xline(ax(2),r.lhat,'--',sprintf('Fit %.4f m',r.lhat),...
        'LabelOrientation','horizontal','Color',c(2,:),'LineWidth',1.4)
    xlabel(ax(2),'Candidate length (m)')
    ylabel(ax(2),'Mean squared state residual')
    lesson_lines(ax(3),r.tseq,[r.runs(1).X(2,:);r.runs(2).X(2,:)]-r.Xref(2,:),...
        ["Nominal" "Identified"],"Angle error (rad)");
    bar(ax(4),1:3,r.summary.meanJ,'FaceColor','flat','CData',c(1:3,:),'EdgeColor','none')
    set(ax(4),'XTick',1:3,'XTickLabel',r.summary.policy)
    ylabel(ax(4),'Executed cost')
end
