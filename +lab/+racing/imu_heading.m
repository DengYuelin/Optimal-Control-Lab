function out = imu_heading(h,gyro,rest,V,heading,fixStd)
    % IMU_HEADING   Planar heading and one constant bias per calibrated gyro.
    % Each row of gyro drives one interval. NaN = missing gyro or heading.
    % heading(j) is the unwrapped relative heading fix at the END of interval j.
    % rest contains stationary samples with the same gyro covariance V.
    arguments
        h (1,1) double {mustBeFinite,mustBePositive}
        gyro (:,:) double {mustBeReal}
        rest (:,:) double {mustBeFinite,mustBeReal}
        V (:,:) double {mustBeFinite,mustBeReal}
        heading (:,1) double {mustBeReal}
        fixStd (1,1) double {mustBeFinite,mustBePositive}
    end
    [n,m] = size(gyro);
    assert(n>=1 && (m==1 || m==2) && size(rest,2)==m && ~isempty(rest) && ...
        isequal(size(V),[m m]) && issymmetric(V) && min(eig(V))>0 && ...
        numel(heading)==n && ~any(isinf([gyro heading]),'all') && ...
        all(any(isfinite(gyro),2)),'lab:ImuInput',...
        'Need one or two gyros, a valid covariance and at least one live gyro per interval.')
    x = [0;mean(rest,1)'];
    Pi = blkdiag(0,V/size(rest,1));
    E = eye(m+1);
    e = E(:,1);
    out.state = zeros(n+1,m+1);
    out.state(1,:) = x';
    out.sigma = zeros(n+1,1);
    out.weights = zeros(n,m);
    for j = 1:n
        g = gyro(j,:);
        live = isfinite(g);
        w = zeros(m,1);
        w(live) = V(live,live)\ones(nnz(live),1);
        w = w/sum(w);
        out.weights(j,:) = w';
        % With minimum-variance weights the difference noise is uncorrelated
        % with the weighted mean. Use the difference only for a bias update.
        if nnz(live)==2
            D = [1 -1];
            [x,Pi] = lab.control.kalman_step(x,Pi,0,D*g',E,0*e,0*E,D*V*D',[0 D]);
        end
        A = E;
        A(1,2:end) = -h*w';
        u = g(live)*w(live);
        W = (h^2*(w'*V*w))*(e*e');
        if isfinite(heading(j))
            [x,Pi] = lab.control.kalman_step(x,Pi,u,heading(j),A,h*e,W,fixStd^2,e');
        else
            x = A*x+h*e*u;
            Pi = A*Pi*A'+W;
        end
        out.state(j+1,:) = x';
        out.sigma(j+1) = sqrt(Pi(1,1));
    end
end
