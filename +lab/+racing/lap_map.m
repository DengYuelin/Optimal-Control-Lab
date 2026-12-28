function [geom,grid] = lap_map()
    % LAP_MAP   Reconstruct RCA2 geometry from the occupancy image and start grid.
    % Rows [x y leftWidth rightWidth] in metres. The end wraps to row one.
    % Use the geometry from 2.13 if the image toolbox is unavailable.
    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    raw = flipud(imread(fullfile(root,'data','RCA2','RCA2.png')));
    % RCA2.yaml. Positive x is right, positive y up.
    cellSize = .05;
    origin = [-24.252060 -8.117816];
    start = [-14.878229 8.393228];
    heading = -3.067317;
    wall = double(raw(:,:,1)) <= .35*double(max(raw(:)));
    grid = struct('cell',cellSize,'origin',origin,'free',~wall,'occupied',wall);
    grid.x = origin(1)+((1:size(wall,2))-.5)*cellSize;
    grid.y = origin(2)+((1:size(wall,1))-.5)*cellSize;
    if exist('bwskel','file') && license('test','image_toolbox')
        region = lab.racing.track_region(grid,start,0);
        geom = lab.racing.track_loop(grid,start,heading,bwskel(region));
    else
        geom = readmatrix(fullfile(root,'data','RCA2','advanced','map.csv'));
    end
end
