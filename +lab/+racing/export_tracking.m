function export_tracking(folder)
    % EXPORT_TRACKING   Freeze lesson 2.5 gains and generate C++ reference samples.
    if nargin<1, folder = fullfile('results','lesson-2.4'); end
    if ~isfolder(folder), mkdir(folder); end
    p = lab.racing.scenario();
    cases = lab.racing.timing_cases();
    servo = cases([cases.id]=="servo");
    cfg = struct('pid',p.pid,'pi',p.pi,'lr',p.lr,'steer',p.steer,'accel',p.accel,...
        'Ts',p.Ts,'dt',p.dt,'s0',p.s0,'finish',p.grid(end),'x0',p.x0,...
        'speeds',p.speeds,'path',[p.s p.xy]);
    for j = 1:numel(p.speeds)
        v = p.speeds(j);
        d = lab.racing.tracking_design(p,v);
        cfg.modes = d.modes;
        for i = 1:numel(d.modes)
            mode = d.modes(i);
            table = d.(mode);
            a = lab.racing.rollout(p,v,servo,"kinematic",table);
            samples = a.samples;
            samples.actual_rad = a.actual(a.sample);
            cfg.ticks(i,j) = height(samples);
            name = sprintf('%s-%.1f.csv',mode,v);
            writematrix(table,fullfile(folder,"schedule-"+name))
            writetable(samples,fullfile(folder,"samples-"+name))
        end
    end
    fid = fopen(fullfile(folder,'scenario.json'),'wt');
    assert(fid>=0,'Failed to write scenario.json.')
    guard = onCleanup(@() fclose(fid));
    fprintf(fid,'%s\n',jsonencode(cfg));
end
