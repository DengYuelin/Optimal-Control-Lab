function scene = cartpole_scene(fig,position,l,xRange,forceMax)
    % CARTPOLE_SCENE   Build the same mechanism for a live step or a saved replay.
    %   The dimensions below are in metres. The cart is illustrative. The
    %   distance from the pivot to the centre of the bob is exactly l.
    c.bg      = [10 21 33]/255;
    c.white   = [238 246 251]/255;
    c.muted   = [156 180 199]/255;
    c.grid    = [37 57 76]/255;
    c.cyan    = [77 232 211]/255;    % true pole
    c.gold    = [255 196 91]/255;    % force on the cart
    c.rose    = [255 123 144]/255;   % actuator noise
    c.violet  = [184 162 255]/255;   % sensor

    fig.Color = c.bg;
    ax = axes('Parent',fig,'Position',position,'Color',c.bg,'Visible','off');
    hold(ax,'on');
    disableDefaultInteractivity(ax);
    ax.Toolbar = [];
    ax.SortMethod = 'childorder';
    xlim(ax,xRange);
    ylim(ax,[-l-0.29 l+0.34]);
    daspect(ax,[1 1 1]);             % never stretch the pendulum
    scale = max(1,ceil(diff(xRange)/9));
    ticks = scale*(ceil(xRange(1)/scale):floor(xRange(2)/scale));
    rail = -0.234;
    for tick = ticks
        line(ax,[tick tick],[rail-0.065 rail+0.025],'Color',c.muted,'LineWidth',1.3);
        text(ax,tick,rail-0.18,sprintf('%g m',tick),'Color',c.muted, ...
            'HorizontalAlignment','center','FontName','Consolas','FontSize',10);
        line(ax,[tick tick],[rail+0.1 l+0.04],'Color',c.grid,'LineStyle',':');
    end
    line(ax,xRange,[rail rail],'Color',c.muted,'LineWidth',2);
    line(ax,xRange,[rail rail]-0.04,'Color',c.grid,'LineWidth',1);
    % Show the fixed task target (p = 0, theta = pi), independent of the cart.
    line(ax,[0 0],[0 l],'Color',c.muted,'LineStyle','--','LineWidth',1.3);
    line(ax,0,l,'Marker','o','MarkerSize',24,'Color',c.muted,'LineWidth',1.2);
    text(ax,0,l+0.23,'Upright','HorizontalAlignment','center', ...
        'Color',c.muted,'FontName','Segoe UI','FontSize',11);

    % Use multiple short segments for a trail that fades toward old samples.
    nBands = 10;
    trail = gobjects(1,nBands);
    for j = 1:nBands
        trail(j) = line(ax,NaN,NaN,'LineWidth',1+j/6, ...
            'Color',c.bg+(c.cyan-c.bg)*j/(nBands+3));
    end

    % The cart translates. Coordinates of every child are local to its pivot.
    cart = hgtransform('Parent',ax);
    wheelRadius = 0.088;
    wheel = gobjects(1,2);
    for j = 1:2
        wheel(j) = hgtransform('Parent',cart);
        disc(wheel(j),0,0,wheelRadius,c.white);
        disc(wheel(j),0,0,0.073,[28 48 70]/255);
        angles = (0:4)*2*pi/5;
        line('Parent',wheel(j),'XData',reshape([zeros(1,5);0.056*cos(angles);nan(1,5)],1,[]), ...
             'YData',reshape([zeros(1,5);0.056*sin(angles);nan(1,5)],1,[]), ...
             'Color',c.muted,'LineWidth',1.4);
        disc(wheel(j),0,0,0.023,c.white);
    end
    rounded(cart,0,-0.018,0.73,0.22,0.067,[25 104 151]/255);
    rounded(cart,0, 0.015,0.73,0.20,0.063,[84 176 231]/255);
    rounded(cart,0, 0.091,0.60,0.019,0.009,[165 218 248]/255);
    for side = [-1 1]
        rounded(cart,0.24*side,0,0.12,0.034,0.016,[25 104 151]/255);
    end
    % Local pole coordinates point down. Rotating through theta maps the
    % tip (0,-l) to (l*sin(theta),-l*cos(theta)), as in cartpole_ct.
    pole = hgtransform('Parent',cart);
    rounded(pole,0,-l/2,0.057,l+0.015,0.027,c.white);
    disc(pole,0,-l,0.120,c.bg);
    disc(pole,0,-l,0.104,c.cyan);
    disc(pole,0,-l,0.044,[7 115 119]/255);
    disc(cart,0,0,0.087,c.bg);
    disc(cart,0,0,0.059,c.white);
    disc(cart,0,0,0.029,[38 80 108]/255);
    % A dashed, hollow overlay marks the latest measured pose, if provided.
    sensor = line(ax,nan,nan,'LineStyle','--','LineWidth',1.5, ...
        'Color',c.violet,'Marker','o','MarkerSize',9);
    arrow = patch(ax,NaN,NaN,c.gold,'EdgeColor','none');

    scene.ax = ax;
    scene.color = c;
    scene.update = @update;
    function update(x,force,z,history)
        p = x(1);
        cart.Matrix = makehgtform('translate',[p 0 0]);
        pole.Matrix = makehgtform('zrotate',x(2));
        for i = 1:2
            wheel(i).Matrix = makehgtform('translate', ...
                [(2*i-3)*0.218 rail+wheelRadius 0],'zrotate',-p/wheelRadius);
        end
        if ~isempty(z)
            set(sensor,'XData',z(1)+[0 l*sin(z(2))],'YData',[0 -l*cos(z(2))]);
        end
        % Arrow length scales linearly with the net applied force during
        % playback. The live view caps the arrow at the 10 N display span.
        d = min(1,abs(force)/forceMax);
        tip = 1.10*d;
        head = min(tip/2,0.12);
        xx = [0 tip-head tip-head tip tip-head tip-head 0];
        yy = [0.022 0.022 0.075 0 -0.075 -0.022 -0.022];
        set(arrow,'XData',p+sign(force)*(0.42+xx),'YData',yy*min(1,head/0.07));
        if ~isempty(history)
            ends = round(linspace(1,size(history,2),nBands+1));
            for i = 1:nBands
                idx = ends(i):ends(i+1);
                set(trail(i),'XData',history(1,idx),'YData',history(2,idx));
            end
        end
    end
end

function disc(group,x,y,r,color)
    a = linspace(0,2*pi,64);
    patch('Parent',group,'XData',x+r*cos(a),'YData',y+r*sin(a), ...
        'FaceColor',color,'EdgeColor','none');
end

function rounded(group,x,y,w,h,r,color)
    % Four quarter-circles with straight segments between tangent points.
    a = linspace(0,pi/2,16)' + (0:3)*pi/2;
    xx = x + (w/2-r)*[1 -1 -1 1] + r*cos(a);
    yy = y + (h/2-r)*[1 1 -1 -1] + r*sin(a);
    patch('Parent',group,'XData',xx(:),'YData',yy(:), ...
        'FaceColor',color,'EdgeColor','none');
end
