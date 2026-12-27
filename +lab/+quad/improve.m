function [plan,K,history] = improve(plan,target,m,Q,R,Qf,count)
    % IMPROVE   Error-state iLQR about a dynamically feasible initial plan.
    % Use Gauss-Newton curvature for the nonlinear rotation residual.
    H = size(plan.U,2);
    cost = @(x,u) score(lab.quad.difference(x,target.X),u-target.U,Q,R,Qf);
    J = cost(plan.X,plan.U);
    Jlist = nan(1,count+1);
    Jlist(1) = J;
    for i = 1:count+1
        % Include the terminal residual derivative Gf in this vectorized call.
        [A,B,G] = lab.quad.linearize(plan.X,[plan.U m.hover],plan.h,m,target.X);
        e = lab.quad.difference(plan.X,target.X);
        du = plan.U-target.U;
        P = G(:,:,end)'*Qf*G(:,:,end);
        p = G(:,:,end)'*Qf*e(:,end);
        K = zeros(4,12,H);
        d = zeros(4,H);
        for k = H:-1:1
            a = A(:,:,k); b = B(:,:,k); g = G(:,:,k);
            uu = R+b'*P*b;
            ux = b'*P*a;
            u = R*du(:,k)+b'*p;
            K(:,:,k) = uu\ux;
            d(:,k) = -(uu\u);
            p = g'*Q*e(:,k)+a'*p+ux'*d(:,k);
            P = g'*Q*g+a'*P*a-ux'*K(:,:,k);
            P = (P+P')/2;
        end
        if i>count || max(abs(d),[],'all')<1e-7, break; end
        accepted = false;
        for alpha = 2.^(0:-1:-8)
            [X,U] = lab.quad.rollout(plan.X(:,1),plan,K,m,alpha*d);
            trial = cost(X,U);
            if isfinite(trial) && trial<J
                J = trial;
                Jlist(i+1) = J;
                plan.X = X;
                plan.U = U;
                accepted = true;
                break
            end
        end
        if ~accepted, break; end
    end
    Jlist = Jlist(isfinite(Jlist));
    history = table((0:numel(Jlist)-1)',Jlist','VariableNames',{'update','J'});
end

function J = score(e,du,Q,R,Qf)
    J = (sum(e(:,1:end-1).*(Q*e(:,1:end-1)),'all')+...
        sum(du.*(R*du),'all')+e(:,end)'*Qf*e(:,end))/2;
end
