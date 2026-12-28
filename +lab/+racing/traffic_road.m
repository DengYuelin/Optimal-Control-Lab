function road = traffic_road(road)
    % TRAFFIC_ROAD   Use the same static lap and steering gains in 3.21-3.26.
    persistent cached
    if nargin==0
        if ~isempty(cached), road = cached; return; end
        road = lab.racing.learned_track();
    end
    [~,xy] = lab.racing.lap_plan(road.geom,.75);
    packet = lab.racing.route_packet(xy,road.grid,true,3.4,.75);
    road.rows = packet.rows;
    road.L = packet.rows(end,1);
    tracker = lab.racing.route_tracker(packet);
    road.gains = tracker.schedule(1,4:6);
    road.p = tracker.p;
    if nargin==0, cached = road; end
end
