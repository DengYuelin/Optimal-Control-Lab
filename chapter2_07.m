function [r,fig] = chapter2_07(varargin)
    % CHAPTER2_07   Compare joint offline policies on the fixed section.
    % [r,fig] = chapter2_07('off'); disp(r.summary)
    [r,fig] = experiment2_06(varargin{:});
    checks = readtable(fullfile(r.folder,'parity.csv'),'TextType','string');
    r.parity = checks(ismember(checks.mode,["ilqr","ilqg"]),:);
    assert(height(r.parity)==2 && all(r.parity.maxAbs<1e-6),'lab:PolicyReplay','Check both policy ports.')
    if nargout==0, disp(r.parity); disp(r.summary); end
end
