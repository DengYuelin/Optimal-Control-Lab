function [K,P,iterations] = discrete_lqr(A,B,Q,R)
    % DISCRETE_LQR   Stationary feedback for an infinite sampled horizon.
    % Each Riccati step adds one more interval before a zero terminal cost.
    % Once the value matrix stops changing, another step gives the same K.
    P = zeros(size(A));
    check_problem(A,B,Q,R,P,1)
    for iterations = 1:10000
        Pold = P;
        [K,P] = riccati_step(A,B,Q,R,Pold);
        if ~all(isfinite(P),'all'), break; end
        if norm(P-Pold,'fro') <= 1e-12*max(1,norm(P,'fro'))
            if max(abs(eig(A-B*K))) < 1
                return
            end
        end
    end
    error('lab:NoConvergence',...
        'No stabilizing fixed point found. Check stabilizability, costs and sampling.');
end
