function [r,fig] = chapter1_13(visible)
    % CHAPTER1_13   Tilt to translate. Can the vehicle stay level in height?
    % r = chapter1_13(); lab.quad.replay(r)
    % X(:,k) = [p_W; q_WB; v_W; omega_B]. U(:,k) gives front, left, rear and right thrusts (N).
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    m = lab.quad.model();
    h = 0.01;
    t = 0:h:3;
    H = numel(t)-1;
    % Half a second in hover, pitch forward, brake, hover again.
    % A pair of opposite angular accelerations gives zero final pitch rate.
    alpha = [zeros(1,50) repelem([1 -1 -1 1 -1 1 1 -1],25) zeros(1,50)]*deg2rad(15)/0.25^2;
    rates = [0 cumsum(alpha*h)];
    angle = [0 cumsum(0.5*h*(rates(1:H)+rates(2:end)))];
    middle = 0.5*(angle(1:H)+angle(2:end));
    weight = m.mass*m.g;
    strategies = ["Hover";"Tilt, fixed lift";"Tilt, compensate"];
    stats = zeros(3,5);
    for j = 1:3
        force = weight*ones(1,H);
        if j==3, force = weight./cos(middle); end
        torque = m.inertia(2)*alpha*(j>1);
        U = m.mix\[force;zeros(1,H);torque;zeros(1,H)];
        X = zeros(13,H+1);
        X(:,1) = m.x0;
        for k = 1:H
            X(:,k+1) = lab.quad.step(X(:,k),U(:,k),h,m);
        end
        r.runs(j) = struct('X',X,'U',U,'force',force);
        stats(j,:) = [X(1,end),X(3,end)-X(3,1),X(10,end),min(U,[],'all'),max(U,[],'all')];
    end
    r.t = t;
    r.model = m;
    r.pitch = angle;
    r.summary = [table(strategies) array2table(stats,...
        'VariableNames',{'distance','altitudeChange','endVz','minN','maxN'})];
    r.replay = struct('t',t,'X',r.runs(3).X,'U',r.runs(3).U,...
        'label',"1.13   Tilt with thrust compensation",'target',r.runs(2).X,'comparison',"Fixed lift");
    if nargout==0
        disp(m.mix)
        disp(r.summary)
    end
    [fig,ax,c] = lesson_figure(visible,"1.13   Four rotors, six degrees of freedom",...
        ["A   Pitch, then brake" "B   Total thrust" "C   Allocate to motors" ...
         "D   Vertical slice at peak pitch" "E   Vertical motion" "F   Horizontal motion"]);
    plot(ax(1),t,rad2deg(angle),'LineWidth',1.7)
    xlim(ax(1),[0 t(end)])
    ylabel(ax(1),'Pitch (deg)')
    xlabel(ax(1),'Time (s)')
    a = r.runs(2); b = r.runs(3);
    names = ["Fixed lift" "Compensated"];
    lesson_lines(ax(2),t,[a.force;b.force],names,"Total thrust (N)");
    lesson_lines(ax(3),t,b.U(1:3,:),["Front" "Left = right" "Rear"],"Thrust (N)");
    pitch = max(angle);
    x = [-0.55 0.55];
    z = -tan(pitch)*x;
    plot(ax(4),x,z,'-o','Color',c(3,:),'LineWidth',3)
    quiver(ax(4),0,0,tan(pitch),1,0,'Color',c(2,:),'LineWidth',2)
    quiver(ax(4),0,0,0,-1,0,'Color',c(1,:),'LineWidth',2)
    plot(ax(4),[0 0 tan(pitch)],[0 1 1],':','Color',c(3,:))
    text(ax(4),0.35,0.9,'Thrust','Color',c(2,:))
    text(ax(4),0.08,-0.9,'Weight','Color',c(1,:))
    text(ax(4),0.46,-0.32,'Front','Color',c(3,:))
    axis(ax(4),'equal')
    xlim(ax(4),[-1 1]), ylim(ax(4),[-1.15 1.15])
    set(ax(4),'XTick',[],'YTick',[])
    xlabel(ax(4),'World x'), ylabel(ax(4),'World z')
    lesson_lines(ax(5),t,[a.X(3,:);b.X(3,:)],names,"Altitude (m)");
    lesson_lines(ax(6),t,[a.X(1,:);b.X(1,:)],names,"Distance (m)");
end
