function [r,fig] = chapter2_12(visible,folder)
%CHAPTER2_12  A frozen vehicle GP, offline gains and online decisions.
%   [r,fig] = chapter2_12();           % bundled INI logs and MATLAB calculations
%   lab.racing.replay_benchmark(r.pair)
%   chapter2_12('on','results/advanced')  % use local simulations
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = fullfile(fileparts(mfilename('fullpath')),'data','RCA2','advanced'); end
    r = lab.racing.benchmark(12,folder);
    fig = lab.racing.plot_benchmark(r,visible);
    if nargout==0, disp(r.summary); end
end
