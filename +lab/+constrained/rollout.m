function run = rollout(p,U,wind)
    % ROLLOUT   Physical score excludes both solver penalties and gusts.
    if nargin<3, wind = zeros(size(U)); end
    X = zeros(size(p.Xref));
    X(:,1) = p.x0;
    for k = 1:numel(U)
        X(:,k+1) = p.step(X(:,k),U(k)+wind(k));
    end
    e = X(1,:)-p.Xref(1,:);
    run = struct('X',X,'U',U,'J',lab.getCost(X,U,p),'error',e,...
        'violation',max(0,max(abs(e))-p.width),'peak',max(abs(U)));
end
