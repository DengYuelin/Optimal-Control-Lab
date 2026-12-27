function [K,dK] = noise_kernel(a,c,ell)
    % NOISE_KERNEL   a is a column of query features, c a row of occupied bin centers.
    % A local smooth term plus a linear trend in transformed command.
    delta = a-c;
    smooth = 4*exp(-0.5*(delta/ell).^2);
    K = smooth + 4*a*c;
    if nargout > 1
        dK = -smooth.*delta/ell^2 + 4*c;  % derivative with respect to a
    end
end
