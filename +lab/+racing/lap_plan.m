function [plan,line] = lap_plan(geom,mu,cap,use)
    % LAP_PLAN   Choose a smooth line and a cyclic grip-limited speed profile.
    % Input [x y widthLeft widthRight] in metres, one lap, no repeated endpoint.
    % Output [offsetLeft (m), target speed (m/s), curvature (1/m)] at each row.
    if nargin<3, cap = 3.4; end
    if nargin<4, use = .76; end
    validateattributes(geom,{'double'},{'2d','ncols',4,'real','finite'})
    validateattributes(mu,{'double'},{'real','scalar','positive','finite'})
    validateattributes(cap,{'double'},{'real','scalar','positive','finite'})
    validateattributes(use,{'double'},{'real','scalar','positive','finite','<=',1})
    assert(size(geom,1)>=8 && all(geom(:,3:4)>.35,'all'),'Insufficient road width.')
    xy = geom(:,1:2);
    ahead = [2:size(xy,1) 1];
    behind = [size(xy,1) 1:size(xy,1)-1];
    chord = xy(ahead,:)-xy(behind,:);
    assert(all(vecnorm(chord,2,2)>1e-6),'Degenerate chord.')
    normal = [-chord(:,2) chord(:,1)]./vecnorm(chord,2,2);

    % With a small normal offset d and uniform spacing h, the new
    % curvature is approximately kappa + d'' + kappa^2*d. Accelerated
    % projected gradient minimizes the squared, h^2-scaled residual.
    limits = min(.40,geom(:,3:4)-.35);
    x = zeros(size(xy,1),1);
    y = x;
    ds0 = vecnorm(xy(ahead,:)-xy,2,2);
    assert(all(ds0>1e-6),'Do not duplicate stations or repeat the first point.')
    h = mean(ds0);
    bend = sum((xy(ahead,:)+xy(behind,:)-2*xy).*normal,2);
    diagonal = (bend/h).^2-2;
    weight = 2e-4;
    for k = 1:800
        trial = bend+y(ahead)+y(behind)+diagonal.*y;
        g = trial(ahead)+trial(behind)+diagonal.*trial+weight*y;
        next = min(limits(:,1),max(-limits(:,2),y-g/(16+weight)));
        y = next+((k-1)/(k+2))*(next-x);
        x = next;
    end
    line = xy+x.*normal;
    step = line(ahead,:)-line;
    ds = vecnorm(step,2,2);
    assert(all(ds>1e-6),'Degenerate line segment.')
    theta = atan2(step(:,2),step(:,1));
    change = theta-theta(behind);
    kappa = 2*atan2(sin(change),cos(change))./(ds+ds(behind));

    % Lateral limit followed by cyclic forward acceleration and backward
    % braking passes. Propagate squared speed to apply v2^2-v1^2=2*a*ds.
    grip = mu*9.81*use;
    v2 = min(cap^2,grip./max(abs(kappa),1e-6));
    reserve = mu*9.81*sqrt(1-use^2);
    drive = min([2.5 .52*grip reserve]);
    brake = min([3.5 .65*grip reserve]);
    for pass = 1:2
        for i = 1:numel(ds)
            j = ahead(i);
            v2(j) = min(v2(j),v2(i)+2*drive*ds(i));
        end
        for i = numel(ds):-1:1
            j = ahead(i);
            v2(i) = min(v2(i),v2(j)+2*brake*ds(i));
        end
    end
    plan = [x sqrt(v2) kappa];
end
