function [r,fig] = experiment2_09(visible,folder)
    % EXPERIMENT2_09   A complete reference lap from the RCA2 occupancy map.
    %   [r,fig] = experiment2_09();           % bundled INI logs and MATLAB calculations
    %   lab.racing.replay_benchmark(r.pair)
    %   experiment2_09('on','results/advanced')  % use local simulations
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = fullfile(fileparts(mfilename('fullpath')),'data','RCA2','advanced'); end
    r = lab.racing.benchmark(9,folder);
    fig = lab.racing.plot_benchmark(r,visible);
    if nargout==0, disp(r.summary); end
end
