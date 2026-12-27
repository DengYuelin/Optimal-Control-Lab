function J = getCost(X,U,p)
    % getCost   The same external score applies to every controller.
    % U contains commanded inputs. The disturbance does not incur effort.
    % Change only p.Uref if you want to penalize deviations from feedforward.
    assert(isequal(size(X),size(p.Xref)) && isequal(size(U),size(p.Uref)) ...
        && size(X,2)==size(U,2)+1,'lab:Horizon','Use H inputs and H+1 states.');
    e = X-p.Xref;
    du = U-p.Uref;
    stage = e(:,1:end-1);
    J = 0.5*(sum(stage.*(p.Q*stage),'all') + sum(du.*(p.R*du),'all') ...
        + e(:,end)'*p.Qf*e(:,end));
end
