function [K,P] = riccati_step(A,B,Q,R,Pnext)
    % RICCATI_STEP   The input sees the next value Hessian through B.
    % Solve G*K = F. The minus sign belongs in the feedback command.
    G = R + B'*Pnext*B;
    F = B'*Pnext*A;
    K = G \ F;
    % Evaluate the original state cost, input cost and next value at -K*e.
    Acl = A-B*K;
    P = Q + K'*R*K + Acl'*Pnext*Acl;
    P = (P+P')/2;
end
