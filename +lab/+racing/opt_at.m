function rows = opt_at(route,s,loop)
    % OPT_AT   Interpolate a road table. Only the lookup wraps, never the state.
    % Columns [s x y psi kappa left right eyRef epsiRef vRef wheelRef].
    s = s(:);
    if loop
        s = mod(s,route(end,1)-route(1,1));
    else
        s = min(route(end,1),max(route(1,1),s));
    end
    if isscalar(s)
        j = min(size(route,1)-1,find(route(:,1)<=s,1,'last'));
    else
        j = discretize(s,route(:,1));
    end
    a = route(j,:);
    delta = route(j+1,:)-a;
    delta(:,4) = mod(delta(:,4)+pi,2*pi)-pi;
    rows = a + delta.*((s-a(:,1))./delta(:,1));
end
