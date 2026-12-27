function [r,fig] = chapter2_13(varargin)
    % CHAPTER2_13   Check the supplied map, then change grip and speed independently.
    % [r,fig] = chapter2_13('off'); disp(r.summary)
    [r,fig] = experiment2_10(varargin{:});
    baseline = lab.racing.benchmark(9,r.folder);
    r.original = baseline.pair;
    % Replay remains usable on machines without Image Processing Toolbox.
    r.geometrySource = "bundled";
    if exist('bwskel','file') && license('test','image_toolbox')
        geometry = lab.racing.lap_map();
        assert(isequal(size(geometry),size(r.map)) && max(abs(geometry-r.map),[],'all')<1e-7,...
            'lab:RaceMap','Map extraction and driving data do not match.')
        r.geometrySource = "occupancy";
    end
    if nargout==0, disp(r.summary); end
end
