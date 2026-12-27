function r = benchmark(experiment,folder)
    % BENCHMARK   Run the MATLAB exercise and load independent INI measurements.
    % Truth columns are used for metrics and plots only.
    % The argument is the original experiment ID, never a syllabus ID.
    % Keep both when passing a result to a plotter or replaying a MAT file.
    r.experiment = experiment;
    r.lesson = lab.racing.experiment_lesson(experiment);
    r.folder = folder;
    matrix = @(name) readmatrix(fullfile(folder,name+".csv"));
    scores = @(name) readtable(fullfile(folder,name+".csv"),'TextType','string');
    log = @(id) lab.racing.race_log(folder,id);
    if ismember(experiment,[6:8 12])
        route = matrix("section");
    else
        route = matrix("lap");
    end
    switch experiment
        case {6,7}
            t = scores("control");
            r.quiet = scores("quiet");
            r.summary = t;
            if experiment==6
                ids = ["control_ilqr_2601" "control_ilqg_2601"];
                labels = ["iLQR" "iLQG"];
                r.local = probe(route,struct('noise',.32),'ilqg',folder);
            else
                ids = ["control_linear_2601" "control_nmpc_2601"];
                labels = ["线性化 MPC" "非线性 MPC"];
                r.linear = probe(route,struct('linear',true),'linear',folder);
                r.local = probe(route,struct(),'ilqr',folder);
            end
        case 8
            r.summary = scores("timing");
            ids = ["timing_warm_2801" "timing_late_2801"];
            labels = ["热启动" "tick 82 迟到"];
            r.failure = log("timing_failed_2801");
            late = log(ids(2));
            assert(late.late(83)==1 && late.sent(83)==late.sent(82) && ...
                late.brake(83)==late.brake(82),'Expected one discarded command.')
            assert(r.failure.brake(83)==-1.5 && r.failure.sent(83)==r.failure.sent(82),...
                'Expected a controlled fallback.')
        case {9,10}
            r.map = matrix("map");
            [r.normal,r.line] = lab.racing.lap_plan(r.map,.75);
            r.low = lab.racing.lap_plan(r.map,.44);
            assert(max(abs(r.normal-matrix("normal")),[],'all')<1e-8)
            assert(max(abs(r.low-matrix("low")),[],'all')<1e-8)
            assert(max(abs(r.normal(:,1)-r.low(:,1)))<1e-12)
            r.summary = [scores("plan");scores("surface");scores("aware");scores("replanned")];
            if experiment==9
                ids = ["plan_normal_2901" "surface_unchanged_2901"];
                labels = ["正常附着" "降低附着，沿用原计划"];
            else
                ids = ["aware_oldplan_2901" "replanned_speed_2901"];
                labels = ["原速度计划" "重规划速度"];
            end
        case 11
            r.summary = [scores("contour");scores("hidden")];
            ids = ["contour_fixed_2901" "contour_free_2901"];
            labels = ["贴近基准赛线" "自主选线"];
            route = matrix("replan");
            r.local = probe(matrix("section"),struct('contour',true,'free_line',true),'mpcc',folder);
        case 12
            r.summary = scores("gpfeedback");
            ids = ["gpfeedback_gpilqg_1211" "gpfeedback_gpmpc_1211"];
            labels = ["GP-iLQG" "GP-MPC"];
            [r.gp,r.quality,r.tanhError] = lab.racing.fit_race_gp(matrix("lap"),...
                log("history_source"),log("history_validation"));
            r.prediction = scores("prediction");
            assert(max(abs(r.gp.basis-matrix("basis")),[],'all')<1e-5,'Recheck GP inputs')
            a = log(ids(1));
            [~,r.sigma] = lab.racing.opt_step(route,[a.sh a.yh a.ph a.vh a.dh],...
                [a.sent a.brake],r.gp);
            cfg = r.gp;
            cfg.iterations = 2;
            [r.u,r.info] = lab.racing.opt_solve(route,[29.25 .04 -.035 2.7 .065],zeros(15,2),cfg);
        case {13,14}
            r.summary = scores("learn");
            r.memory = matrix("memory");
            assert(all(diff(r.memory(:,1))>0) && all(diff(r.memory(:,6))<=0))
            for k = 1:height(r.summary)
                a = log(r.summary.id(k));
                % Same physical bend as the original RCA2 28-44 m window.
                [s,i] = unique(a.s,'stable');
                forward = [true; s(2:end)>cummax(s(1:end-1))];
                hits = interp1(s(forward),a.t(i(forward)),[25.1 31 39.5]);
                r.summary.entryS(k) = hits(2)-hits(1);
                r.summary.exitS(k) = hits(3)-hits(2);
                r.summary.bendS(k) = hits(3)-hits(1);
            end
            cfg = struct('loop',true,'contour',true,'free_line',true,...
                'memory',r.memory,'iterations',2);
            if experiment==13
                ids = ["learn_gp_0" "learn_lmpc_0"];
                labels = ["GP-MPC" "LMPC"];
            else
                ids = ["learn_base_2" "learn_fusion_2"];
                labels = ["基准 MPC" "GP + 终端记忆"];
                cfg.basis = matrix("basis");
                cfg.inv = matrix("inverse");
            end
            [r.u,r.info] = lab.racing.opt_solve(route,[30 .03 0 2.6 0],zeros(15,2),cfg);
        case 15
            r.summary = scores("sac");
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            r.training = readtable(fullfile(root,'data','RCA2','policy','training.csv'));
            ids = ["sac_75_1501" "sac_60_1501"];
            labels = ["SAC    μ = 0.75" "SAC    μ = 0.60"];
        case 16
            r.summary = [scores("blind1");scores("blind2")];
            r.practice = [scores("blind1_practice");scores("blind2_practice")];
            r.slide = scores("slide");
            r.extra = scores("extra");
            r.loose = log("slide1_loose");
            r.reserve = log("slide1_reserve");
            for i = find(r.summary.stage=="post")'
                b = r.summary(i,:);
                ix = r.practice.mode==b.mode & r.practice.mu==b.mu;
                assert(sum(r.practice.steps(ix))==b.practice && b.practice==1100,...
                    'Practice budget mismatch.')
            end
            ids = ["blind1_sac_first" "blind1_sac_post"];
            labels = ["SAC 首次" "追加练习后"];
        otherwise
            error('lab:Lesson','Expected original racing experiment 6 through 16.')
    end
    a = log(ids(1));
    b = log(ids(2));
    [ok,loc] = ismember(ids,r.summary.id);
    assert(all(ok),'Missing episode summary')
    r.pair = struct('route',route,'lesson',"2."+r.lesson,'labels',labels,...
        'runs',{{a,b}},'status',r.summary.status(loc)');
end

function demo = probe(route,options,mode,folder)
    options.iterations = 2;
    x = [29.25 .04 -.035 2.7 .065];
    [demo.u,demo.info,demo.K,demo.x] = lab.racing.opt_solve(route,x,zeros(15,2),options);
    expected = readmatrix(fullfile(folder,"reference-"+mode+".csv"));
    assert(max(abs(demo.u-expected),[],'all')<1e-6,'Solver replay mismatch')
end
