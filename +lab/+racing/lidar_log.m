function [z,truth,scans] = lidar_log(folder)
    % LIDAR_LOG   Entire 2.20 incident. Each row of range is one lidar frame.
    % z and truth use the original 10 ms step. Scans start at zero, 25 Hz.
    if nargin<1 || strlength(string(folder))==0
        root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
        folder = fullfile(root,'data','RCA2','sensing');
    end
    [z,truth] = lab.racing.sensing_log(folder);
    a = readmatrix(fullfile(folder,'lap-scans.csv'));
    scans.t = z.t(1:4:end);
    scans.angle = -2.35+(0:10:1070)'*4.7/1079;
    n = numel(scans.angle);
    assert(isequal(size(a),[n*numel(scans.t) 3]) && all(isfinite(a),'all') && ...
        max(abs(a(:,1)-repelem(scans.t,n)))<1e-8 && ...
        max(abs(a(:,2)-repmat(scans.angle,numel(scans.t),1)))<1e-8 && ...
        all(a(:,3)>0 & a(:,3)<30),'lab:Scan','Invalid full-incident lidar tape.')
    scans.range = reshape(a(:,3),n,[])';
end
