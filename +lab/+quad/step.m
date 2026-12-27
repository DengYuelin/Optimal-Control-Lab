function Y = step(X,U,h,m)
    % STEP   Hold the four thrusts for h seconds. Columns are independent.
    % X = [world p; unit q_WB, scalar first; world v; body omega].
    % Use midpoint angular velocity and half-step thrust direction.
    % U = four thrusts (N). Wrench = [total thrust (N); body torque (N m)].
    wrench = m.mix*U;
    torque = wrench(2:4,:);
    w = X(11:13,:);
    q = X(4:7,:);
    v = X(8:10,:);
    wm = w+(h/2)*angular(w,torque,m.inertia);
    qm = lab.quad.product(q,lab.quad.rotation((h/2)*wm));
    a = lab.quad.up(qm).*(wrench(1,:)/m.mass)-[0;0;m.g];
    qn = lab.quad.product(q,lab.quad.rotation(h*wm));
    Y = [X(1:3,:)+h*v+0.5*h^2*a;qn./vecnorm(qn);v+h*a;...
         w+h*angular(wm,torque,m.inertia)];
end

function alpha = angular(w,tau,I)
    % Euler rigid-body equation for a diagonal inertia matrix.
    gyroscopic = (I([3 1 2])-I([2 3 1])).*w([2 3 1],:).*w([3 1 2],:);
    alpha = (tau-gyroscopic)./I;
end
