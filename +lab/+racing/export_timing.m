function export_timing(folder)
    % EXPORT_TIMING   Reference replay plus the INI timing experiments for 2.3.
    if nargin<1, folder = fullfile('results','lesson-2.2'); end
    lab.racing.export_case(folder)
    cases = lab.racing.timing_cases();
    live = cases([cases.mode]=="servo");
    % jsonencode maps the disabled trigger (Inf) to null.
    fid = fopen(fullfile(folder,'timing.json'),'wt');
    assert(fid>=0,'Unable to export timing cases')
    guard = onCleanup(@() fclose(fid));
    fprintf(fid,'%s\n',jsonencode(live));
end
