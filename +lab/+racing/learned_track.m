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
    road = lab.racing.loop_road(g,scan,source);
    saved = road;
end
