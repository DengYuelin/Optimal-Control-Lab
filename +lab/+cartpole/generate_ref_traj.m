function [XOUT,UOUT] = generate_ref_traj(x0, obj, xgoal, dt, T)
    % generate_ref_traj  Swing up using energy, then latch the balancing LQR.
    % XOUT(:,k) is the state BEFORE UOUT(k). There is no terminal input.
    % The energy feedback below uses the course's unit masses, l and g.
    % We intentionally use Euler here to preserve the original reference.
    [~,Ac,Bc] = lab.cartpole.cartpole_ct(xgoal,0,obj);
    Alin = eye(4) + dt*Ac;
    Blin = dt*Bc;

    % infinite horizon dt LQR
    Q = eye(obj.m);
    R = eye(obj.n);
    K = lab.control.discrete_lqr(Alin,Blin,Q,R);    % u = ustar - K*(x - xgoal);
    
    N = round(T/dt) + 1;
    assert(N >= 2 && abs((N-1)*dt-T) < 1e-10, 'T must be a positive multiple of dt.')
    useLQR = false;
    XOUT = zeros(obj.m,N);
    UOUT = zeros(obj.n,N-1);
    XOUT(:,1) = x0;
    xk = x0;
    
    % Energy based controller gains
    ke = 7;
    kp = 1;
    kd = 1;
    Egoal = 1;

    % jump start controller
    % when idx = 1
    ddotx = 0.1;
    uk = (2-cos(xk(2))^2)*ddotx-sin(xk(2))*cos(xk(2))-(xk(4)^2)*sin(xk(2)); %energy based-method
    xk = lab.cartpole.dynamics_dt_euler(@lab.cartpole.cartpole_ct,xk,uk,obj,dt);
    XOUT(:,2) = xk;
    UOUT(1) = uk;
    
    for idx = 2:N-1
        % decide which controller to use
        if abs((xk(2)-xgoal(2))) < 0.6
            useLQR = true;
        end

        if ~useLQR
            E = 0.5*xk(4)^2-cos(xk(2));
            Ec = E - Egoal;
            ddotx = ke*xk(4)*cos(xk(2))*Ec - kp*xk(1) - kd*xk(3);
            uk = (2-cos(xk(2))^2)*ddotx-sin(xk(2))*cos(xk(2))-(xk(4)^2)*sin(xk(2)); %energy based-method
            % simu
            xk = lab.cartpole.dynamics_dt_euler(@lab.cartpole.cartpole_ct,xk,uk,obj,dt);
        else
            uk = 0 - K*(xk - xgoal); % LQR control law
            % simu
            xk = lab.cartpole.dynamics_dt_euler(@lab.cartpole.cartpole_ct,xk,uk,obj,dt);
        end
        assert(all(isfinite(xk)), 'Swing-up diverged at step %d.',idx)
        % Balance to the end, even if we reach the tolerance early.
        XOUT(:,idx+1) = xk;
        UOUT(idx) = uk;
    end
end
