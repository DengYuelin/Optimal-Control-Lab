function [r,fig] = chapter1_03(visible,probBias,seed)
    % CHAPTER1_03   Infer velocity. Can a constant encoder bias be inferred too?
    % [r,fig] = chapter1_03('off',0.6,748); disp(r.bayes.scores)
    if nargin < 1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin < 2, probBias = 0.6; end
    if nargin < 3, seed = 748; end
    [cases,d] = lab.examples.partial_sensing();
    r.design = d;

    %% One measurement, two possible positions. No new trajectory is needed.
    offset = cases(2).problem.sensorBias;
    r.bayes = lab.examples.encoder_ambiguity(d.K,offset,probBias);

    %% Keep the gain fixed. Within each comparison reuse the same noise.
    base = lab.examples.double_integrator();
    r.process = cart_trial(base([base.name]=="process"),seed);
    r.sensors = cart_trial(base([base.name]=="sensors"),seed);
    r.position = cart_trial(cases(1),seed);
    r.biased = cart_trial(cases(2),seed);
    r.displaced = cart_trial(cases(3),seed);
    r.summary = r.position.scores(:,{'policy','velocityEstimateRMSE','rmsForce','positionRMSE','J'});
    a = r.biased.runs;
    b = r.displaced.runs;
    r.readingGap = max(abs(a.Z-b.Z));
    r.commandGap = max(abs(a.U-b.U));
    if nargout==0
        disp(r.summary)
        fprintf('Maximum reading gap %.2g m, command gap %.2g N\n',r.readingGap,r.commandGap)
        disp(r.bayes.scores)
    end

    [fig,ax,color] = lesson_figure(visible,"1.3   What can one position encoder tell us?",...
        ["A   Reconstructing velocity" "B   Two identical readings" "C   Which position is more likely?" ...
         "D   Same gain, different commands" "E   Where is each cart?" "F   Which estimate minimizes risk?"]);
    t = r.position.problem.tseq;
    x = r.position.runs;
    lesson_lines(ax(1),t,[x(2).Xfbk(2,:)-x(2).X(2,:);x(3).Xfbk(2,:)-x(3).X(2,:)],...
        [x(2:3).name],"Velocity error (m/s)");
    lesson_lines(ax(4),t,[x(2).U;x(3).U],[x(2:3).name],"Commanded force (N)");
    labels = ["Biased encoder" "Displaced cart"];
    lines = lesson_lines(ax(2),t,100*[a.Z;b.Z],labels,"Encoder reading (cm)");
    % Open circles expose the coincident trace beneath them.
    set(lines(2),'LineStyle','none','Marker','o','MarkerSize',4,'LineWidth',1)
    set(lines(1),'LineStyle','-','LineWidth',1)
    lesson_lines(ax(5),t,100*[a.X(1,:);b.X(1,:)],labels,"True position (cm)");

    %% The same posterior is scored two ways. Axes are in cm for readability.
    cm = 100*r.bayes.position;
    w = r.bayes.posterior;
    bar(ax(3),cm,w,0.38,'FaceColor',color(3,:),'EdgeColor','none')
    xlim(ax(3),[min(cm)-5 max(cm)+5])
    ylim(ax(3),[0 1])
    xticks(ax(3),unique(cm))
    xlabel(ax(3),'True position (cm)')
    ylabel(ax(3),'Posterior probability')
    guess = linspace(min(cm)-2,max(cm)+2,201);
    risk = w.'*(guess-cm).^2;
    plot(ax(6),guess,risk,'Color',color(3,:),'LineWidth',1.6)
    s = r.bayes.scores;
    for i = 1:2
        marker = plot(ax(6),100*s.estimate(i),1e4*s.mse(i),'o','Color',color(i,:),...
            'LineWidth',2,'MarkerSize',12-3*i);
        if i==2, marker.MarkerFaceColor = color(i,:); end
    end
    xlim(ax(6),guess([1 end]))
    xlabel(ax(6),'Proposed estimate (cm)')
    ylabel(ax(6),'Expected squared error (cm^2)')
    legend(ax(6),["Risk" "MAP" "MMSE"],'Location','southoutside',...
        'Orientation','horizontal','Box','off','FontSize',9)
end
