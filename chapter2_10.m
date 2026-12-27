function [r,fig] = chapter2_10(visible,folder)
%CHAPTER2_10  Same path, reduced surface friction and speed replanning.
%   [r,fig] = chapter2_10();           % bundled INI logs and MATLAB calculations
%   lab.racing.replay_benchmark(r.pair)
%   chapter2_10('on','results/advanced')  % use local simulations
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = fullfile(fileparts(mfilename('fullpath')),'data','RCA2','advanced'); end
    r = lab.racing.benchmark(10,folder);
    fig = lab.racing.plot_benchmark(r,visible);
    if nargout==0, disp(r.summary); end
end
