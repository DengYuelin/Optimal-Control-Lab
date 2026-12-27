function export_case(folder)
    % EXPORT_CASE   Reproduce the two reference traces and the frozen C++ inputs.
    % Usage from the repo root: lab.racing.export_case
    if nargin<1, folder = fullfile('results','lesson-2.1'); end
    if ~isfolder(folder), mkdir(folder); end
    p = lab.racing.scenario();
    setup = struct('pid',p.pid,'pi',p.pi,'lr',p.lr,'steer',p.steer,...
        'accel',p.accel,'Ts',p.Ts,'dt',p.dt,'s0',p.s0,'finish',p.grid(end),...
        'speeds',p.speeds,'path',[p.s p.xy],'x0',p.x0);
    for i = 1:numel(p.speeds)
        a = lab.racing.rollout(p,p.speeds(i));
        assert(a.status=="finished",'Incomplete reference run')
        setup.ticks(i) = height(a.samples);
        writetable(a.samples,fullfile(folder,sprintf('samples-%.1f.csv',a.vRef)))
        writematrix(lab.racing.pid_memory(a,p),fullfile(folder,sprintf('memory-%.1f.csv',a.vRef)))
    end
    fid = fopen(fullfile(folder,'scenario.json'),'wt');
    assert(fid>=0,'Unable to create scenario.json')
    guard = onCleanup(@() fclose(fid));
    fprintf(fid,'%s\n',jsonencode(setup));
end
