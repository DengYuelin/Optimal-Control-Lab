function [r,fig] = chapter2_14(varargin)
    % CHAPTER2_14   Trade path error for progress and test two grip hypotheses.
    % [r,fig] = chapter2_14('off'); disp(r.summary)
    [r,fig] = experiment2_11(varargin{:});
    hidden = lab.racing.race_log(r.folder,'hidden_free_2901');
    % The optional observer sees only time and estimated states.
    r.belief = lab.racing.grip_belief(r.pair.route,hidden(:,{'t','sh','ph','vh','dh'}));
    if nargout==0, disp(r.summary); end
end
