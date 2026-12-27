function [r,fig] = chapter1_02(visible,pushN)
    % CHAPTER1_02   Track a moving target and reject an unknown force.
    % [r,fig] = chapter1_02('off',-1); disp(r.summary)
    if nargin < 1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin < 2, pushN = 1; end
    validateattributes(pushN,{'double'},{'scalar','real','finite'});
    [cases,d] = lab.examples.double_integrator();
    track = cases([cases.name]=="tracking");
    push = cases([cases.name]=="bias");
    push.problem.bias = pushN*push.problem.bias;
    d.predictedOffset = push.problem.bias(end)/d.K(1);
    r.design = d;

    %% Two isolated questions. Add the planned force, then handle a surprise.
    track.policies(2).name = "Feedback + FF";
    r.tracking = cart_trial(track);
    r.bias = cart_trial(push);

    %% Combine the same reference and push. The reference ends at rest.
    combined = push;
    combined.name = "combined";
    p = push.problem;
    ref = track.problem;
    n = size(ref.Uref,2);
    p.Uref(:,1:n) = ref.Uref;
    p.Xref(:,1:n) = ref.Xref(:,1:n);
    p.Xref(:,n+1:end) = repmat(ref.Xref(:,end),1,size(p.Xref,2)-n);
    combined.problem = p;
    % The two feedback designs are distinct. Toggle feedforward within each.
    combined.policies = repelem(push.policies,2);
    names = ["LQR" "LQR + FF" "LQI" "LQI + FF"];
    for i = 1:4
        combined.policies(i).feedforward = mod(i,2)==0;
        combined.policies(i).name = names(i);
    end
    r.combined = cart_trial(combined);
    r.summary = r.combined.scores(:,{'policy','positionRMSE','endOffset','rmsForce'});
    if nargout==0
        disp(r.tracking.scores(:,{'policy','positionRMSE','J','peakForce'}))
        disp(r.bias.scores(:,{'policy','endOffset','endVelocity'}))
        disp(r.summary)
    end

    [fig,ax] = lesson_figure(visible,"1.2   Known target motion and an unknown push",...
        ["A   A reference that accelerates and stops" "B   What happens on the first command?" ...
         "C   Holding position against a constant force" "D   Tracking under the same push"]);
    x = r.tracking.runs;
    lesson_lines(ax(1),ref.tseq,[x(1).X(1,:);x(2).X(1,:);ref.Xref(1,:)],...
        [[x.name] "Target"],"Position (m)");
    lesson_lines(ax(2),ref.tseq,[x(1).U;x(2).U],[x.name],"Commanded force (N)");
    x = r.bias.runs;
    lesson_lines(ax(3),p.tseq,100*[x(1).X(1,:);x(2).X(1,:)],[x.name],"Position (cm)");
    x = r.combined.runs;
    lesson_lines(ax(4),p.tseq,100*([x(1).X(1,:);x(2).X(1,:);x(3).X(1,:);x(4).X(1,:)]...
        -p.Xref(1,:)),names,"Position error (cm)");
    k = find(p.bias~=0,1);
    if ~isempty(k)
        for i = 3:4
            xline(ax(i),p.tseq(k),':',sprintf('%+g N',p.bias(k)),...
                'LabelOrientation','horizontal','Color',[0.35 0.39 0.44])
        end
    end
end
