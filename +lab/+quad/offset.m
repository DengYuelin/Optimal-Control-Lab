function y = offset(x,d)
    % OFFSET   Right perturbation in the reference body frame.
    q = lab.quad.product(x(4:7,:),lab.quad.rotation(d(4:6,:)));
    y = [x(1:3,:)+d(1:3,:);q./vecnorm(q);x(8:13,:)+d(7:12,:)];
end
