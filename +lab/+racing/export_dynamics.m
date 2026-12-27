function export_dynamics(folder)
    % EXPORT_DYNAMICS   Freeze lesson 2.4 parameters and create C++ replay inputs.
    if nargin<1, folder = fullfile('results','lesson-2.3'); end
    lab.racing.export_case(folder)
    p = lab.racing.scenario();
    q = lab.racing.tire_params(p);
    fid = fopen(fullfile(folder,'tires.json'),'wt');
    assert(fid>=0,'Failed to create tires.json')
    guard = onCleanup(@() fclose(fid));
    fprintf(fid,'%s\n',jsonencode(q));
    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    for series = ["ini","servo20"]
        for v = p.speeds
            f = sprintf('%s-%.1f.csv',series,v);
            a = readtable(fullfile(root,'data','RCA2',f));
            vx = a.vx_mps(1:end-1);
            delta = a.actual_rad(1:end-1);
            linear = lab.racing.predict_lateral(vx,delta,q,"linear");
            bounded = lab.racing.predict_lateral(vx,delta,q,"bounded");
            ref = [vx delta linear.vy linear.yawRate bounded.vy bounded.yawRate];
            writematrix(ref,fullfile(folder,"reference-"+f))
        end
    end
end
