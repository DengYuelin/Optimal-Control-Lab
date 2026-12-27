function hFig = draw_cartpole(x,u,obj)
    % DRAW_CARTPOLE   Draw one state. Keep the original draw_cartpole(x,u) call.
    %   x = [p; theta; v; omega], with theta = 0 pointing straight down.
    %   u is the applied force in newtons. Pass obj as a third input to draw
    %   a pole of length obj.l instead of the original nominal 1 m.
    %   Use play_cartpole for a complete trajectory, measurements and video.

    if nargin < 3, obj.l = 1; end
    persistent fig scene poleLength readout
    if isempty(fig) || ~isgraphics(fig) || ~isgraphics(scene.ax) || poleLength ~= obj.l
        if ~isempty(fig) && isgraphics(fig), delete(fig); end
        poleLength = obj.l;
        fig = figure('Name','Cart-pole','NumberTitle','off', ...
            'MenuBar','none','ToolBar','none','Position',[120 140 900 540]);
        span = max(2.75,2.35*obj.l);
        scene = cartpole_scene(fig,[0.03 0.02 0.94 0.87],obj.l,[-span span],10);
        readout = text(scene.ax,0.50,1.06,'','Units','normalized', ...
            'HorizontalAlignment','center','Color',scene.color.white, ...
            'FontName','Consolas','FontSize',14,'Interpreter','none');
    end

    % The cart and the pole are rigid bodies. Only their transforms change.
    scene.update(x,u,[],[]);
    readout.String = sprintf('Cart  %+.2f m     Angle  %+.1f deg     Force  %+.2f N', ...
        x(1),rad2deg(x(2)),u);
    hFig = fig;
    drawnow limitrate
end
