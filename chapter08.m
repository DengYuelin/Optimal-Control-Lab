function [results,fig] = chapter08(varargin)
    % CHAPTER08   Original MPC experiment 1.8, now lesson 1.12.
    % chapter08('on',20,50) still selects a 20 N push and a 50-step window.
    [results,fig] = chapter1_12(varargin{:});
    if nargout==0
        fprintf('Upright LQR vs first MPC gain, infinity norm = %.2g\n',results.gainError)
        disp(results.summary)
    end
end
