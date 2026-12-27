function [r,fig] = chapter2_06(varargin)
    % CHAPTER2_06   Close the loop with noisy estimates, score independently.
    % [r,fig] = chapter2_06('off'); disp(r.summary)
    [r,fig] = experiment2_05(varargin{:});
    if nargout==0, disp(r.design.search); disp(r.summary); end
end
