function [r,fig] = experiment2_13(visible,folder)
    % EXPERIMENT2_13   Terminal memory and the second corner of an S-bend.
    %   [r,fig] = experiment2_13();           % bundled INI logs and MATLAB calculations
    %   lab.racing.replay_benchmark(r.pair)
    %   experiment2_13('on','results/advanced')  % use local simulations
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, folder = fullfile(fileparts(mfilename('fullpath')),'data','RCA2','advanced'); end
    r = lab.racing.benchmark(13,folder);
    fig = lab.racing.plot_benchmark(r,visible);
    if nargout==0, disp(r.summary); end
end
