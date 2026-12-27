function a = race_log(folder,id)
    % RACE_LOG   Read a single run from a fresh WSL experiment or the offline bundle.
    csv = fullfile(folder,string(id)+".csv");
    if isfile(csv)
        a = readtable(csv);
    else
        raw = load(fullfile(folder,'traces.mat'),'columns',char(id));
        a = array2table(raw.(id),'VariableNames',strsplit(strtrim(raw.columns),','));
    end
    assert(height(a)>1 && a.t(1)==0 && all(diff(a.t)>0),'Invalid episode clock.')
    assert(all(isfinite(a{:,:}),'all'),'Invalid episode data.')
    assert(all(abs(a.brake)<=6+1e-9 & a.sent>=-.466 & a.sent<=.434),'Invalid command.')
end
