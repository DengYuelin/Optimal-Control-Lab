function export_noise(folder)
    % EXPORT_NOISE   Export MATLAB observations, reference commands and disturbance tapes.
    if nargin<1, folder = fullfile('results','lesson-2.5'); end
    if ~isfolder(folder), mkdir(folder); end
    p = lab.racing.scenario();
    d = lab.racing.noise_design(p);
    cfg = struct('pid',p.pid,'pi',p.pi,'lr',p.lr,'steer',p.steer,'accel',p.accel,...
        'Ts',p.Ts,'dt',p.dt,'s0',p.s0,'finish',p.grid(end),'x0',p.x0,...
        'path',[p.s p.xy],'target',d.v,'seed',d.seed,'cases',d.cases,...
        'base',d.base,'schedules',d.schedules,'gaussian',d.gaussian);
    for mode = d.cases
        a = lab.racing.noisy_run(p,d,mode,d.seed(1));
        writematrix(a.sample,fullfile(folder,"reference-"+mode+".csv"))
        cfg.counts.(mode) = size(a.sample,1);
    end
    for seed = d.seed
        modes = d.cases;
        if seed~=d.seed(1), modes = d.gaussian; end
        for mode = modes
            file = sprintf('noise-%s-%d.csv',mode,seed);
            tape = lab.racing.noise_tape(d,mode,seed,ceil(40/p.Ts));
            writematrix(tape,fullfile(folder,file))
        end
    end
    fid = fopen(fullfile(folder,'scenario.json'),'wt');
    assert(fid>=0,'Failed to write scenario.json.')
    guard = onCleanup(@() fclose(fid));
    fprintf(fid,'%s\n',jsonencode(cfg));
end
