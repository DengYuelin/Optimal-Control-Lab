function [pose,info] = icp_match(target,seed,angle,range)
    % ICP_MATCH   Local point-to-line alignment of one scan to a fixed target.
    % seed and pose are [xR yR psi] in the coordinates of target. If rejected
    % return the prediction unchanged. info.rms is a fit residual in metres,
    % not a guarantee that the correct location was found.
    arguments
        target (1,1) struct
        seed (1,3) double {mustBeReal,mustBeFinite}
        angle double {mustBeReal}
        range double {mustBeReal}
    end
    assert(numel(angle)==numel(range),'lab:Scan','Use one range per bearing.')
    angle = angle(:);
    range = range(:);
    keep = isfinite(angle) & range>0 & range<30;
    info = struct('ok',false,'n',0,'rms',Inf,'iterations',0,'ratio',0,...
        'normalGram',zeros(2));
    pose = seed;
    if nnz(keep)<12 || nnz(target.valid)<3, return; end
    body = lab.racing.scan_points(zeros(nnz(keep),3),angle(keep),range(keep),target.mount);
    x = target.xy(:,1);
    y = target.xy(:,2);
    trial = seed;
    done = false;
    for k = 0:12
        c = cos(trial(3));
        s = sin(trial(3));
        arm = body*[c s;-s c];
        world = trial(1:2)+arm;
        idx = lab.racing.icp_candidates(target,world);
        realId = max(idx,1);
        dx = reshape(x(realId),size(idx))-world(:,1);
        dy = reshape(y(realId),size(idx))-world(:,2);
        d2 = dx.^2+dy.^2;
        d2(idx==0 | ~reshape(target.valid(realId),size(idx))) = Inf;
        [best,col] = min(d2,[],2);
        use = find(best<.32^2);
        info.n = numel(use);
        info.iterations = k;
        if info.n<12, return; end
        hit = idx(sub2ind(size(idx),use,col(use)));
        n = target.normal(hit,:);
        residual = sum(n.*(world(use,:)-target.center(hit,:)),2);
        if done || k==12
            info.rms = sqrt(mean(residual.^2));
            info.normalGram = n'*n/info.n;
            lambda = eig(info.normalGram);
            info.ratio = max(0,min(lambda))/max(lambda);
            info.ok = info.rms<.12;
            if info.ok, pose = trial; end
            return
        end
        % Refresh point correspondences after each damped Gauss-Newton step.
        J = [n, -n(:,1).*arm(use,2)+n(:,2).*arm(use,1)];
        w = .04./max(.04,abs(residual)); % Huber weights, metres
        weighted = J'.*w';
        delta = -(weighted*J+.1*eye(3))\(weighted*residual);
        trial = trial+delta';
        done = norm(delta(1:2))<.0002 && abs(delta(3))<.0001;
    end
end
