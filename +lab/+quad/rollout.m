function [X,U] = rollout(x0,ref,K,m,kff)
    % ROLLOUT   Nonlinear plant from one initial condition. No clipping.
    % U_k = Uref_k + kff_k - K_k*dx_k. Pass -Kilqr for signed iLQR gains.
    if nargin<5, kff = zeros(size(ref.U)); end
    H = size(ref.U,2);
    X = zeros(13,H+1);
    X(:,1) = x0;
    U = ref.U;
    for k = 1:H
        dx = lab.quad.difference(X(:,k),ref.X(:,k));
        U(:,k) = ref.U(:,k)+kff(:,k)-K(:,:,min(k,end))*dx;
        X(:,k+1) = lab.quad.step(X(:,k),U(:,k),ref.h,m);
    end
end
