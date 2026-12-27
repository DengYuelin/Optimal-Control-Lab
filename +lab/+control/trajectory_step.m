function [Xnew,Unew] = trajectory_step(p,X,U,kseq,Kseq,alpha)
    % TRAJECTORY_STEP   Test a signed iLQR/DDP correction on the nonlinear plant.
    % Scale only the feedforward term. The feedback corrects state deviations.
    Xnew = zeros(size(X));
    Unew = zeros(size(U));
    Xnew(:,1) = p.x0;
    for k = 1:numel(U)
        dx = Xnew(:,k)-X(:,k);
        Unew(k) = U(k) + alpha*kseq(1,1,k) + Kseq(:,:,k)*dx;
        Xnew(:,k+1) = p.step(Xnew(:,k),Unew(k));
    end
end
