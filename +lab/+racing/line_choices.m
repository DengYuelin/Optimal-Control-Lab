function lines = line_choices(geom)
    % LINE_CHOICES   Same lateral box, three closed paths through the learned map.
    % Optimize actual polygon length in the normal offsets (convex). Use
    % lap_plan from 2.13 unchanged for the approximate curvature objective.
    xy = geom(:,1:2);
    n = size(xy,1);
    ahead = [2:n 1];
    behind = [n 1:n-1];
    chord = xy(ahead,:)-xy(behind,:);
    normal = [-chord(:,2) chord(:,1)]./vecnorm(chord,2,2);
    bounds = min(.40,geom(:,3:4)-.35);
    assert(all(bounds>0,'all'),'lab:LineWidth','Insufficient room for the offset box.')
    % The gradient at one vertex is incoming unit vector minus outgoing.
    project = @(u) min(bounds(:,1),max(-bounds(:,2),u));
    x = zeros(n,1);
    y = x;
    step = .008;
    for i = 1:3000
        d = xy+y.*normal;
        edge = d(ahead,:)-d;
        t = edge./max(1e-10,vecnorm(edge,2,2));
        gradient = sum((t(behind,:)-t).*normal,2);
        next = project(y-step*gradient);
        if max(abs(next-y))<1e-9 && max(abs(next-x))<1e-8
            x = next;
            break
        end
        y = next+(i-1)/(i+2)*(next-x);
        x = next;
    end
    [plan,low] = lab.racing.lap_plan(geom,.75);
    lines.labels = ["center" "short" "smooth"];
    lines.xy = {xy,xy+x.*normal,low};
    lines.offset = [zeros(n,1) x plan(:,1)];
    lines.bounds = bounds;
    lines.iterations = i;
    shortEdge = lines.xy{2}(ahead,:)-lines.xy{2};
    t = shortEdge./vecnorm(shortEdge,2,2);
    g = sum((t(behind,:)-t).*normal,2);
    lines.residual = max(abs(project(x-step*g)-x))/step;
end
