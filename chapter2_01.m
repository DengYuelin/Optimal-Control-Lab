function [r,fig] = chapter2_01(visible)
    % CHAPTER2_01   Pick a rear-axle error and test one PID at two speeds.
    % [r,fig] = chapter2_01('off'); lab.racing.replay(r)
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    [r,fig] = experiment2_01(visible);
    if nargout==0, disp(r.summary); end
end
