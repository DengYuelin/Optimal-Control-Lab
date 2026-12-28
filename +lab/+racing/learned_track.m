function road = learned_track(source)
    % LEARNED_TRACK   Reintegrate 3.13's verified keyframes in the launch frame.
    % Only onboard logs enter the learned baseline. No original map or truth.
    % With no image toolbox, use the bundled 3.13 skeleton only for thinning.
    arguments
        source (1,1) string {mustBeMember(source,["auto" "bundled" "extract"])} = "auto"
    end
    if source=="auto"
        source = "bundled";
        if exist('bwskel','file') && license('test','image_toolbox'), source = "extract"; end
    end
    persistent saved
    if ~isempty(saved) && saved.source==source, road = saved; return; end
    [z,scan] = lab.racing.explore_log();
    a = lab.racing.slam_frontend(z,scan);
    g = lab.racing.loop_graph(a,scan);
    assert(g.verified,'lab:OpenTrack','No verified closure. Keep exploring.')
    q = g.after(g.key,:);
    part.angle = scan.angle;
    part.range = scan.range(g.key,:);
    lo = floor(min(q(:,1:2),[],1))-7;
    hi = ceil(max(q(:,1:2),[],1))+7;
    grid = lab.racing.grid_map(q,part,.05,6,[lo(1) hi(1) lo(2) hi(2)]);
    road.grid = grid;
    road.margin = .08;
    road.key = q;
    road.time = scan.t(g.frame);
    road.radius = .30;
    [road.region,road.holes] = lab.racing.track_region(grid,[0 0],road.radius);
    assert(road.holes==1,'lab:LoopShape','Expected a single hole. Check the free-space map.')
    road.source = source;
    if source=="extract"
        road.skeleton = bwskel(road.region);
    else
        root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
        ij = readmatrix(fullfile(root,'data','RCA2','explore','skeleton.csv'));
        road.skeleton = false(size(road.region));
        road.skeleton(sub2ind(size(road.region),ij(:,1),ij(:,2))) = true;
        assert(all(road.region(road.skeleton)),'lab:Skeleton','Rebuild after any map change.')
    end
    [road.geom,road.cycle] = lab.racing.track_loop(grid,[0 0],0,road.skeleton);
    saved = road;
end
