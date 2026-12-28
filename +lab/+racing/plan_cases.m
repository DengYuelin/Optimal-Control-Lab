function batch = plan_cases(group)
    % PLAN_CASES   Identical path, speed and tracker inputs for MATLAB and INI.
    arguments
        group (1,1) string {mustBeMember(group,["lines","detours"])}
    end
    if group=="lines"
        road = lab.racing.learned_track();
        lines = lab.racing.line_choices(road.geom);
        batch.lines = lines;
        for k = 1:3
            packet = lab.racing.route_packet(lines.xy{k},road.grid,true,1.6);
            % Deliberate ablation. Even the short line gets the same speed.
            packet.rows(:,10) = 1.6;
            run = design(lines.labels(k),packet,0,true);
            batch.cases(k) = run;
        end
        batch.grid = road.grid;
    else
        scene = lab.racing.detour_scene("half");
        batch.scene = scene;
        methods = ["astar" "hybrid"];
        caps = [1.6 2.4 3.4];
        for k = 1:2
            d = lab.racing.detour_search(scene,methods(k));
            batch.search(k) = d;
            if d.status~="found" || ~d.smooth.accepted
                batch.stop = lab.racing.detour_stop(scene,1.6);
                batch.cases = [];
                return
            end
            path = d.smooth;
            for j = 1:numel(caps)
                packet = lab.racing.route_packet(path.pose(:,1:2),scene.grid,false,caps(j),.75,...
                    [path.pose(:,3) path.kappa]);
                id = methods(k)+string(round(10*caps(j)));
                batch.cases(2*(j-1)+k) = design(id,packet,1,false);
            end
        end
        batch.grid = scene.truth;
    end
end

function task = design(id,packet,delay,forced)
    task.id = id;
    task.packet = packet;
    task.tracker = lab.racing.route_tracker(packet,forced);
    task.delay = delay;
    task.initial = 1.6;
end
