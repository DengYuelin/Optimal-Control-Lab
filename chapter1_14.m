function [r,fig] = chapter1_14(visible)
    % CHAPTER1_14   Change just the quaternion sign at the sensor.
    % r = chapter1_14(); lab.quad.replay(r)
    % X(4:7,:) holds scalar-first q_WB. Rows 4:6 of the local error are rotation vectors (rad).
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    m = lab.quad.model();
    h = 0.02;
    t = 0:h:3;
    H = numel(t)-1;
    [A,B] = lab.quad.linearize(m.x0,m.hover,h,m);
    Q = diag([15 15 20 8 8 4 3 3 4 0.2 0.2 0.3]);
    K = lab.control.discrete_lqr(A,B,Q,eye(4));
    x = lab.quad.offset(m.x0,[zeros(3,1);0;0;deg2rad(35);zeros(6,1)]);
    signMask = ones(1,H);
    signMask(t(1:H)>=0.2 & t(1:H)<0.6) = -1;
    method = ["Vector part";"Local rotation";"Local, no flip"];
    for j = 1:3
        X = zeros(13,H+1);
        U = zeros(4,H);
        X(:,1) = x;
        for k = 1:H
            z = X(:,k);
            if j<=2, z(4:7) = signMask(k)*z(4:7); end
            e = lab.quad.difference(z,m.x0);
            if j==1
                % Tempting near identity, invalid at the opposite sign.
                e(4:6) = 2*(z(5:7)-m.x0(5:7));
            end
            U(:,k) = m.hover-K*e;
            X(:,k+1) = lab.quad.step(X(:,k),U(:,k),h,m);
        end
        r.runs(j) = struct('X',X,'U',U,'error',lab.quad.difference(X,m.x0));
    end
    r.model = m;
    r.t = t;
    r.K = K;
    r.A = A;
    r.B = B;
    r.signMask = signMask;
    r.summary = table(method,arrayfun(@(a) max(abs(a.U-r.runs(3).U),[],'all'),r.runs)',...
        arrayfun(@(a) rad2deg(abs(a.error(6,end))),r.runs)',...
        arrayfun(@(a) max(a.U,[],'all'),r.runs)',...
        'VariableNames',{'method','commandGap','endYawDeg','peakN'});

    % Evaluate both laws at EXACTLY the same pose with either sign.
    angles = -90:2:90;
    q = lab.quad.rotation([zeros(2,numel(angles));deg2rad(angles)]);
    xs = [repmat(m.x0(1:3),1,numel(angles));q;zeros(6,numel(angles))];
    local = m.hover-K*lab.quad.difference(xs,m.x0);
    xs(4:7,:) = -xs(4:7,:);
    other = m.hover-K*lab.quad.difference(xs,m.x0);
    r.localGap = max(abs(local-other),[],'all');
    r.naiveGap = max(abs(4*K(:,4:6)*q(2:4,:)),[],'all');

    % Check the local discrete Jacobians using a mixed perturbation.
    scale = 2.^(-1:-1:-9);
    dx = (1:12)'/12;
    du = [1;-1;-1;1]/2;
    perturbed = lab.quad.offset(m.x0,dx*scale);
    next = lab.quad.step(perturbed,m.hover+du*scale,h,m);
    residual = lab.quad.difference(next,m.x0)-(A*dx+B*du)*scale;
    r.check = table(scale',vecnorm(residual)','VariableNames',{'scale','errorNorm'});
    r.replay = struct('t',t,'X',r.runs(2).X,'U',r.runs(2).U,...
        'label',"1.14   Hover recovery with sign flips",'target',[],'comparison',"",...
        'yaw',r.runs(2).error(6,:));
    if nargout==0
        disp(r.summary)
        fprintf('Identical poses, opposite signs: vector gap %.4f N, local gap %.3g N\n',r.naiveGap,r.localGap)
        disp(r.check)
    end
    [fig,ax,c] = lesson_figure(visible,"1.14   Store 13 numbers, control 12 errors",...
        ["A   Same pose, two sensor signs" "B   Sign flipped from 0.2 to 0.6 s" ...
         "C   Physical heading" "D   Check the local linearization"]);
    plot(ax(1),angles,4*abs(K(1,6)*q(4,:)),'LineWidth',1.6)
    plot(ax(1),angles,abs(local(1,:)-other(1,:)),'LineWidth',1.6)
    xlabel(ax(1),'Yaw (deg)')
    ylabel(ax(1),'Motor 1 gap (N)')
    names = ["Vector part" "Local rotation"];
    legend(ax(1),names,'Location','southoutside','Orientation','horizontal','Box','off')
    a = r.runs(1); b = r.runs(2);
    lesson_lines(ax(2),t,[a.U(1,:);b.U(1,:)],names,"Front thrust (N)");
    lesson_lines(ax(3),t,rad2deg([a.error(6,:);b.error(6,:)]),names,"Yaw (deg)");
    for i = 2:3
        xregion(ax(i),0.2,0.6,'FaceColor',c(3,:),'FaceAlpha',0.08,'HandleVisibility','off');
    end
    plot(ax(4),scale,r.check.errorNorm,'-o','LineWidth',1.6)
    set(ax(4),'XScale','log','YScale','log')
    xlabel(ax(4),'Perturbation scale')
    ylabel(ax(4),'One-step residual norm')
end
