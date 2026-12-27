function [r,fig] = chapter2_04(varargin)
    % CHAPTER2_04   Predict yaw from the same measured steering reversal.
    % [r,fig] = chapter2_04('off'); disp(r.summary)
    [r,fig] = experiment2_03(varargin{:});
    r.summary = r.pulses;
    if nargout==0, disp(r.pulses); disp(r.closed); end
end
