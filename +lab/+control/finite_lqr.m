function [Kseq,Pseq] = finite_lqr(A,B,Q,R,Qf,H)
    % FINITE_LQR   H controls, H+1 states. Include the last state once.
    % Use A(:,:,k), B(:,:,k) for a time-varying linearization (TVLQR).
    % A single page repeats for every k. Q and R follow the same rule.
    % Tracking assumes a feasible reference. At time k apply
    % u = Uref(:,k) - Kseq(:,:,k)*(x-Xref(:,k)).
    check_problem(A,B,Q,R,Qf,H)
    nx = size(A,1);
    nu = size(B,2);
    Kseq = zeros(nu,nx,H);
    Pseq = zeros(nx,nx,H+1);
    Pseq(:,:,H+1) = Qf;
    for k = H:-1:1
        Ak = A(:,:,min(k,size(A,3)));
        Bk = B(:,:,min(k,size(B,3)));
        Qk = Q(:,:,min(k,size(Q,3)));
        Rk = R(:,:,min(k,size(R,3)));
        [Kseq(:,:,k),Pseq(:,:,k)] = riccati_step(Ak,Bk,Qk,Rk,Pseq(:,:,k+1));
    end
end
