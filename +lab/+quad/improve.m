function [plan,L,history] = improve(plan,target,m,Q,R,Qf,count)
    % IMPROVE   Error-state iLQR about a dynamically feasible initial plan.
    % L is the subtractive rollout gain. Signed iLQR gains are kff and -L.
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
        L = zeros(4,12,H);
        kff = zeros(4,H);
        for k = H:-1:1
            a = A(:,:,k); b = B(:,:,k); g = G(:,:,k);
            Quu = R+b'*P*b;
            Qux = b'*P*a;
            Qu = R*du(:,k)+b'*p;
            L(:,:,k) = Quu\Qux;
            kff(:,k) = -(Quu\Qu);
            p = g'*Q*e(:,k)+a'*p+Qux'*kff(:,k);
            P = g'*Q*g+a'*P*a-Qux'*L(:,:,k);
            P = (P+P')/2;
        end
        if i>count || max(abs(kff),[],'all')<1e-7, break; end
        accepted = false;
        for alpha = 2.^(0:-1:-8)
            [X,U] = lab.quad.rollout(plan.X(:,1),plan,L,m,alpha*kff);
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
