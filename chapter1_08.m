function [r,fig] = chapter1_08(visible,speedLimit)
    % CHAPTER1_08   When should energy feedback hand over to upright LQR?
    % [r,fig] = chapter1_08('off',0.4); lab.cartpole.replay(r)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, speedLimit = 0.4; end
    r = lab.examples.cartpole_switch(speedLimit);
    [obj,dt] = lab.cartpole.nominal_model();
    r.replay = struct('trace',r.runs(1,1),'dt',dt,'plant',obj,'title',"1.8   Energy to LQR");
    if nargout==0, disp(r.summary); end

    [fig,ax,c] = lesson_figure(visible,"1.8   Swing up with the cart, then balance",...
        ["A   Swing from rest" "B   Energy relative to the upright target" ...
         "C   Fast arrival near the top" "D   How much rail does the recovery use?"]);
    t = r.tseq;
    names = ["Angle only" "Angle + speed"];
    swing = r.runs(1,:);
    fast = r.runs(3,:);
    lesson_lines(ax(1),t,[swing(1).X(2,:);swing(2).X(2,:)],names,"Pole angle (rad)");
    yline(ax(1),pi,':','Upright','LabelHorizontalAlignment','left')
    lesson_lines(ax(2),t,[swing(1).energy;swing(2).energy]-1,names,"Energy error (J)");
    lesson_lines(ax(3),t,[fast(1).X(2,:);fast(2).X(2,:)]-pi,names,"Angle from upright (rad)");
    lesson_lines(ax(4),t,[fast(1).X(1,:);fast(2).X(1,:)],names,"Cart position (m)");
    yline(ax(4),[-1 1]*r.travelLimit,':','Color',c(3,:),'LineWidth',1.3)
    peak = max([abs(fast(1).X(1,:)) abs(fast(2).X(1,:)) r.travelLimit]);
    ylim(ax(4),1.08*[-peak peak])
    for i = 1:2
        mark(ax(1),swing(i),swing(i).X(2,:),c(i,:))
        mark(ax(2),swing(i),swing(i).energy-1,c(i,:))
        mark(ax(3),fast(i),fast(i).X(2,:)-pi,c(i,:))
        mark(ax(4),fast(i),fast(i).X(1,:),c(i,:))
    end
end

function mark(ax,run,y,color)
    k = find(run.isLQR,1);
    if ~isempty(k)
        plot(ax,run.switchTime,y(k),'o','Color',color,'MarkerSize',7,...
            'LineWidth',1.5,'Clipping','off')
    end
end
