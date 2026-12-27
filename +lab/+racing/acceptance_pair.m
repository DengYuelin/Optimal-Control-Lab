function pair = acceptance_pair(folder,ids,labels,status,lesson)
    % ACCEPTANCE_PAIR   Read two independent INI episodes on the common RCA2 map.
    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    route = readmatrix(fullfile(root,'data','RCA2','advanced','lap.csv'));
    logs = {lab.racing.race_log(folder,ids(1)),lab.racing.race_log(folder,ids(2))};
    pair = struct('route',route,'labels',labels,'lesson',lesson,'status',status,'runs',{logs});
end
