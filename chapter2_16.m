function [r,fig] = chapter2_16(varargin)
    % CHAPTER2_16   Audit a stored lap before using a soft terminal cost.
    % [r,fig] = chapter2_16('off'); disp(r.summary)
    [r,fig] = experiment2_14(varargin{:});
    early = lab.racing.benchmark(13,r.folder);
    r.early = early.pair;
    % Screening only. Estimated wheel angle is a poor proxy during slip.
    r.demand = r.memory(:,4).^2.*abs(tan(r.memory(:,5)))/.256;
    mu = [.75;.44];
    gap = mu'*9.81-r.demand;
    r.screen = table(mu,min(gap,[],1)',sum(gap<0,1)',...
        'VariableNames',{'mu','minReserveMps2','flaggedSamples'});
    if nargout==0, disp(r.screen); disp(r.summary); end
end
