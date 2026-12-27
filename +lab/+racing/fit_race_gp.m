function [gp,quality] = fit_race_gp(route,source,heldout)
%FIT_RACE_GP  Fit the same 18-centre dictionary used on the INI training lap.
% Only black-box state estimates and accepted actions enter the fit.
    x = [source.sh source.yh source.ph source.vh source.dh];
    u = [source.sent source.brake];
    assert(all(diff(source.t)>.039) && ~any(source.late),'Use a complete on-time source lap.')
    pred = lab.racing.opt_step(route,x(1:end-1,:),u(1:end-1,:),struct('loop',true));
    Y = (x(2:end,3:4)-pred(:,3:4))/.04;
    ok = x(1:end-1,4)>.9;
    F = [x(1:end-1,4)/1.3 x(1:end-1,5)/.18 u(1:end-1,2)/3];
    F = F(ok,:);
    n = 18;
    assert(height(F)>=n,'Not enough transitions')
    % Gaussian smoothing with reflected boundaries, sigma 1.5 ticks.
    w = exp(-.5*((-6:6)/1.5).^2);
    smooth = conv2(Y([6:-1:1 1:end end:-1:end-5],:),w'/sum(w),'valid');
    smooth = smooth(ok,:);
    idx = zeros(n,1);
    [~,idx(1)] = min(sum((F-mean(F,1)).^2,2));
    nearest = inf(size(F,1),1);
    distances = zeros(size(F,1),n);
    for j = 1:n
        distances(:,j) = sum((F-F(idx(j),:)).^2,2);
        nearest = min(nearest,distances(:,j));
        if j<n, [~,idx(j+1)] = max(nearest); end
    end
    [~,bin] = min(distances,[],2);
    avg = zeros(n,5);
    for j = 1:n
        avg(j,:) = mean([F(bin==j,:) smooth(bin==j,:)],1);
    end
    centres = avg(:,1:3);
    K = kernel(centres,centres);
    gp.inv = (K+diag(.04+1./accumarray(bin,1)))\eye(n);
    gp.basis = [centres gp.inv*avg(:,4:5)];
    base = errors(route,heldout,struct());
    corrected = errors(route,heldout,gp);
    quality = array2table([sqrt(mean(base.^2,1));sqrt(mean(corrected.^2,1))],...
        'VariableNames',{'yawRate','accel'},'RowNames',{'base','GP'});
end

function Y = errors(route,a,options)
    x = [a.sh a.yh a.ph a.vh a.dh];
    u = [a.sent a.brake];
    idx = find(x(1:end-1,4)>.9 & diff(a.t)>.039 & ~a.late(1:end-1));
    options.loop = true;
    pred = lab.racing.opt_step(route,x(idx,:),u(idx,:),options);
    Y = (x(idx+1,3:4)-pred(:,3:4))/.04;
end

function K = kernel(X,Z)
    K = exp(-.5*((X(:,1)-Z(:,1)').^2+(X(:,2)-Z(:,2)').^2+(X(:,3)-Z(:,3)').^2));
end
