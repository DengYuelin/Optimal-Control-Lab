function a = diagnose_lap(bias,warp,cap,delay)
    % DIAGNOSE_LAP   Rerun one empty lap with controlled interface errors.
    % bias: lateral pose error (m), warp: peak vertical map shear (m),
    % cap: speed ceiling (m/s), delay: command queue length (40 ms ticks).
    arguments
        bias (1,1) double {mustBeFinite,mustBeReal}
        warp (1,1) double {mustBeFinite,mustBeReal}
        cap (1,1) double {mustBeFinite,mustBePositive}
        delay (1,1) double {mustBeFinite,mustBeInteger,mustBeNonnegative}
    end
    road = lab.racing.traffic_road();
    [grid,geom] = mapEstimate(road,warp);
    [~,line] = lab.racing.lap_plan(geom,.75);
    plan = lab.racing.route_packet(line,grid,true,cap);
    a.rows = plan.rows;
    a.lengthM = a.rows(end,1);
    % Extend across the seam so the driver's own station estimate cannot
    % stop the experiment before the independently timed physical gate.
    extra = plan.rows(2:9,:);
    extra(:,1) = extra(:,1)+a.lengthM;
    plan.rows = [plan.rows;extra];
    plan.closed = false;
    t = lab.racing.route_tracker(plan);
    start = road.rows(1,2:4);
    t.initial = start;
    sensor = @(q,~) q+bias*[-sin(q(3)) cos(q(3)) 0];
    run = lab.racing.follow_route(t,road.grid,1.6,delay,.75,"bounded",sensor);
    a = score(a,t,run,start,road.L);
end

function [grid,geom] = mapEstimate(road,warp)
    grid = road.grid;
    geom = road.geom;
    if warp==0, return; end
    % Warp the grid and its baseline together. Outside the copied image
    % no cell is free. Re-measure the two widths on the warped grid.
    shift = @(x) warp*max(0,1-((x+14)/5).^2).^3;
    [ny,nx] = size(grid.free);
    y = (1:ny)'-round(shift(grid.x)/grid.cell);
    valid = y>=1 & y<=ny;
    index = min(ny,max(1,y))+(0:nx-1)*ny;
    grid.free = valid & grid.free(index);
    grid.occupied = valid & grid.occupied(index);
    geom(:,2) = geom(:,2)+shift(geom(:,1));
    baseline = lab.racing.route_packet(geom(:,1:2),grid,true,1.6);
    geom(:,3:4) = baseline.rows(1:end-1,6:7);
end

function a = score(a,t,run,start,lengthM)
    d = run.X(:,1:2)-start(1:2);
    along = d*[cos(start(3));sin(start(3))];
    across = d*[-sin(start(3));cos(start(3))];
    travelled = cumsum(vecnorm(diff(run.X(:,1:2)),2,2));
    k = find(travelled>.9*lengthM & along(1:end-1)<0 & ...
        along(2:end)>=0 & abs(across(2:end))<=.50,1);
    a.lapS = NaN;
    a.status = run.status;
    last = numel(run.t);
    if ~isempty(k) && run.gap(k+1)>0
        f = -along(k)/(along(k+1)-along(k));
        a.lapS = run.t(k)+f*t.p.dt;
        a.status = "finished";
        last = k+1;
    elseif a.status=="finished"
        a.status = "missed";
    end
    a.t = run.t(1:last);
    a.X = run.X(1:last,:);
    a.wall = run.gap(1:last);
    a.ticks = run.ticks(run.ticks.t<a.t(end)-1e-9,:);
    % Measure true tracking error to this run's assigned line. The sensor
    % is not used for scoring, even when its error is small in feedback.
    rows = round(a.ticks.t/t.p.dt)+1;
    j = t.p.first;
    actual = zeros(height(a.ticks),1);
    for i = 1:numel(rows)
        [~,actual(i),~,j] = lab.racing.project(a.X(rows(i),:),t.p,j);
    end
    a.ticks.trueEy = actual;
    a.rmsCm = 100*sqrt(mean(actual.^2));
    a.seenCm = 100*sqrt(mean(a.ticks.ey.^2));
    a.gapM = min(a.wall);
end
