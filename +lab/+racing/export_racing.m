function export_racing(folder)
    % EXPORT_RACING   Shared 40 ms benchmark inputs for 2.7 onward.
    % Full-lap geometry is generated from RCA2.png, independent of the S-bend CSV.
    if nargin<1, folder = fullfile('results','advanced'); end
    if ~isfolder(folder), mkdir(folder); end
    p = lab.racing.scenario();
    yaw = interp1(p.midS,p.midYaw,p.s,'linear','extrap');
    k = movmean(gradient(yaw,p.s),5);
    widths = zeros(numel(k),2);
    normal = [-sin(yaw) cos(yaw)];
    for j = 1:2
        for i = 1:numel(k)
            dist = (0:.025:5)';
            xy = p.xy(i,:)+(3-2*j)*dist*normal(i,:);
            grid = floor((xy-p.origin)/p.cell)+1;
            good = all(grid>=1 & grid<=fliplr(size(p.wall)),2);
            hit = true(size(dist));
            hit(good) = p.wall(sub2ind(size(p.wall),grid(good,2),grid(good,1)));
            widths(i,j) = min([5;dist(hit)]);
        end
    end
    v = min(3.1,sqrt(4.6./max(abs(k),.01)));
    for i = numel(v)-1:-1:1
        v(i) = min(v(i),sqrt(v(i+1)^2+5*p.ds(i)));
    end
    seg = [p.s p.xy yaw k widths zeros(numel(k),2) v atan(p.L*k)];
    writematrix(seg,fullfile(folder,'section.csv'))
    geom = lab.racing.lap_map();
    writematrix(geom,fullfile(folder,'map.csv'))
    writematrix(lab.racing.lap_plan(geom,.75),fullfile(folder,'normal.csv'))
    writematrix(lab.racing.lap_plan(geom,.44),fullfile(folder,'low.csv'))
end
