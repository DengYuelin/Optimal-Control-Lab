function idx = icp_candidates(target,xy)
    % ICP_CANDIDATES   Enumerate nearby wall samples for a batch of queries.
    if isfield(target,'lookup')
        cellId = floor((xy-target.origin)/target.side)+1;
        cellId = min(target.extent,max(1,cellId));
        row = cellId(:,1)+target.extent(1)*(cellId(:,2)-1);
        idx = target.lookup(row,:);   % zeros denote empty slots
    else
        idx = repmat(1:size(target.xy,1),size(xy,1),1);
    end
end
