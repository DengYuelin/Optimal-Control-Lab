function [road,ego,leader] = traffic_scene(scene,t)
    % TRAFFIC_SCENE   Simulator-only script for the same RCA2 straight.
    % t includes the sensor warm-up. Only the static road goes to the driver.
    arguments
        scene (1,1) string {mustBeMember(scene,["steady","slow","stop","hard","shift","narrow"])}
        t (:,1) double {mustBeReal,mustBeFinite}
    end
    road = lab.racing.traffic_road();
    start = -14;
    speed = 1.2;
    gap = 2.4;
    when = Inf;
    decel = 6;
    switch scene
        case "steady"
            speed = 2.4;
        case "stop"
            speed = 2.4;
            when = 1.2;
        case "hard"
            speed = 1.6;
            gap = 1.4;
            when = 2.5;
            decel = 8;
        case "narrow"
            % Temporary parallel walls around the original line. Both the
            % known grid and lidar see these walls, never a 'narrow' flag.
            grid = road.grid;
            cols = find(grid.x>=-16 & grid.x<=4);
            [~,d,yaw] = lab.racing.traffic_project(road,[grid.x(cols)' zeros(numel(cols),1)]);
            walls = abs(grid.y'.*cos(yaw')+d')>=.31;
            grid.free(:,cols) = grid.free(:,cols) & ~walls;
            grid.occupied(:,cols) = grid.occupied(:,cols) | walls;
            road.grid = grid;
    end
    ego = [lab.racing.traffic_pose(road,start+2.4*t) 2.4*ones(size(t))];
    elapsed = max(0,t-when);
    braking = min(speed/decel,elapsed);
    distance = speed*t-decel*braking.*(elapsed-braking/2);
    s = start+road.p.length+gap+distance;
    d = zeros(size(t));
    vy = d;
    if scene=="shift"
        u = min(1,max(0,(t-.60)/1.20));
        d = .65*u.^3.*(10-15*u+6*u.^2);
        vy = .65/1.20*30*u.^2.*(1-u).^2;
    end
    pose = lab.racing.traffic_pose(road,s,d);
    v = max(0,speed-decel*braking);
    pose(:,3) = pose(:,3)+atan2(vy,v);
    leader = [pose v];
end
