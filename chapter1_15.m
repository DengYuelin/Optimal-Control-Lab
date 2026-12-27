function [r,fig] = chapter1_15(visible)
    % CHAPTER1_15   Time the same 3-D path twice, then fly the slower clock.
    % r = chapter1_15(); lab.quad.replay(r)
    % TVLQR uses -r.K(:,:,k)*dx. The signed iLQR gain r.Kilqr equals -r.L.
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    r = lab.quad.tracking();
    m = r.model;
    ref = r.ref;
    tv = r.runs(2);
    il = r.runs(3);
    r.replay = struct('t',ref.t,'X',il.X,'U',il.U,...
        'label',"1.15   Error-state iLQR",'target',ref.X,'comparison',"Timed path");
    if nargout==0
        disp(r.demands)
        disp(r.summary)
        disp(r.history)
    end
    [fig,ax,c] = lesson_figure(visible,"1.15   One path, two clocks, four motors",...
        ["A   Climb and turn" "B   Requested tilt" "C   Rotor demand envelopes" ...
         "D   Position error, first 2 s" "E   Correcting the front rotor" "F   Replan from TVLQR"]);
    p = ref.X(1:3,:);
    plot3(ax(1),p(1,:),p(2,:),p(3,:),'Color',c(3,:),'LineWidth',1.8)
    plot3(ax(1),p(1,[1 end]),p(2,[1 end]),p(3,[1 end]),'o','Color',c(2,:),...
        'MarkerFaceColor',c(2,:))
    view(ax(1),[-42 23])
    grid(ax(1),'on')
    xlabel(ax(1),'x (m)'), ylabel(ax(1),'y (m)'), zlabel(ax(1),'z (m)')
    requests = [r.fast ref];
    for i = 1:2
        a = requests(i);
        plot(ax(2),a.s,rad2deg(a.tilt),'Color',c(i,:),'LineWidth',1.7)
        lo = min(a.U,[],1); hi = max(a.U,[],1);
        s = a.s(1:end-1);
        fill(ax(3),[s fliplr(s)],[lo fliplr(hi)],c(i,:),...
            'EdgeColor',c(i,:),'FaceAlpha',0.25,'LineWidth',1.1)
    end
    yline(ax(2),rad2deg(m.maxTilt),':','35 deg','Color',c(3,:),'HandleVisibility','off')
    yline(ax(3),[0 m.fmax],':','Color',c(3,:),'HandleVisibility','off')
    ylabel(ax(2),'Tilt (deg)')
    ylabel(ax(3),'Thrust (N)')
    for i = 2:3
        xlabel(ax(i),'Progress')
        legend(ax(i),["4 s" "8 s"],'Location','southoutside','Orientation','horizontal','Box','off')
    end
    names = ["TVLQR" "iLQR"];
    lesson_lines(ax(4),ref.t,[vecnorm(tv.X(1:3,:)-p);vecnorm(il.X(1:3,:)-p)],...
        names,"Distance to timed target (m)");
    lesson_lines(ax(5),ref.t,[tv.U(1,:);il.U(1,:)]-r.runs(1).U(1,:),...
        names,"Thrust correction (N)");
    xlim(ax(4),[0 2]), xlim(ax(5),[0 0.8])
    plot(ax(6),r.history.update,r.history.J,'-o','Color',c(2,:),'LineWidth',1.7)
    xlim(ax(6),[-0.15 max(r.history.update)+0.15])
    xlabel(ax(6),'Accepted iLQR updates')
    ylabel(ax(6),'Executed cost')
end
