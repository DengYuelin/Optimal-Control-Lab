function [r,fig] = chapter2_15(varargin)
    % CHAPTER2_15   Keep the GP fixed, change when the policy is recomputed.
    % [r,fig] = chapter2_15('off'); disp(r.summary)
    [r,fig] = experiment2_12(varargin{:});
    r.oneStep = r.quality;
    r.oneStep.Properties.VariableNames = {'headingErrorRateRadPerS','accelMps2'};
    r.oneStep{'tanh',:} = r.tanhError;
    if nargout==0, disp(r.oneStep); disp(r.summary); end
end
