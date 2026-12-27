function [A,B,G] = linearize(X,U,h,m,target)
    % LINEARIZE   Differentiate one discrete step between local frames.
    % Inputs are H current states and H commands. No terminal column.
    % Optional G is the tracking residual Jacobian for Gauss-Newton iLQR.
    step = @(x,u) lab.quad.step(x,u,h,m);
    nominal = step(X,U);
    H = size(X,2);
    F = zeros(12,16,H);
    delta = 1e-5;
    basis = delta*eye(16);
    if nargout>2, G = zeros(12,12,H); end
    for i = 1:16
        dp = basis(1:12,i);
        du = basis(13:16,i);
        xp = lab.quad.offset(X,dp);
        xm = lab.quad.offset(X,-dp);
        a = lab.quad.difference(step(xp,U+du),nominal);
        b = lab.quad.difference(step(xm,U-du),nominal);
        F(:,i,:) = reshape((a-b)/(2*delta),12,1,H);
        if nargout>2 && i<=12
            a = lab.quad.difference(xp,target);
            b = lab.quad.difference(xm,target);
            G(:,i,:) = reshape((a-b)/(2*delta),12,1,H);
        end
    end
    A = F(:,1:12,:);
    B = F(:,13:16,:);
end
