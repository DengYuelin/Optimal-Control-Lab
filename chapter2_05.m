function [r,fig] = chapter2_05(varargin)
    % CHAPTER2_05   Separate feedforward, speed scheduling and time-varying gains.
    % [r,fig] = chapter2_05('off'); disp(r.summary)
    [r,fig] = experiment2_04(varargin{:});
    if nargout==0, disp(r.straight); disp(r.ini); end
end
