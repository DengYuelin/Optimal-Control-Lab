function opt_export(folder)
    % OPT_EXPORT   Seven fixed-input reference solves for the C++ deployment check.
    % Run after exporting section.csv. The synthetic GP and lap samples exercise
    % the interfaces only; actual training uses the observed racing histories.
    if nargin<1, folder = fullfile('results','advanced'); end
    route = readmatrix(fullfile(folder,'section.csv'));
    x = [29.25 .04 -.035 2.7 .065];
    U0 = zeros(15,2);
    for name = ["ilqr" "ilqg" "linear" "mpcc" "gp" "memory" "fusion"]
        cfg = struct('mu',.75,'iterations',2);
        if name=="ilqg", cfg.noise = .32; end
        if name=="linear", cfg.linear = true; end
        if ismember(name,["mpcc" "memory" "fusion"])
            cfg.contour = true;
            cfg.free_line = true;
        end
        if ismember(name,["gp" "fusion"])
            cfg.basis = [2 .25 0 -.2 .15; 2 .55 .4 .1 -.13];
            cfg.inv = eye(2)*.4;
            cfg.robust = true;
        end
        if ismember(name,["memory" "fusion"])
            cfg.memory = [0 0 0 3 0 8; 7 0 0 3 0 5; 12 .05 0 2.7 .03 4; 24 0 0 3 0 0];
        end
        U = lab.racing.opt_solve(route,x,U0,cfg);
        writematrix(U,fullfile(folder,"reference-"+name+".csv"))
    end
end
