function [XOUT,UOUT,isLQR] = generate_ref_traj(x0, obj, xgoal, dt, T, options)
    % GENERATE_REF_TRAJ   Swing up using energy, then latch the balancing LQR.
    % XOUT(:,k) is the state BEFORE UOUT(k). There is no terminal input.
    % The energy feedback below uses the course's unit masses, l and g.
    % We intentionally use Euler here to preserve the original reference.
    % The original five arguments keep the kick and angle-only latch.
    % Use kick=false for a moving start that needs a decision at t=0.
    arguments
        x0
        obj
        xgoal
        dt
        T
        options.angleLimit (1,1) double {mustBePositive} = 0.6
        options.speedLimit (1,1) double {mustBePositive} = Inf
        options.kick (1,1) logical = true
    end
    [~,Ac,Bc] = lab.cartpole.cartpole_ct(xgoal,0,obj);
    Alin = eye(4) + dt*Ac;
    Blin = dt*Bc;

    % Infinite-horizon discrete LQR at the upright equilibrium.
    Q = eye(obj.m);
    R = eye(obj.n);
    K = lab.control.discrete_lqr(Alin,Blin,Q,R);    % u = ustar - K*(x - xgoal);

    N = round(T/dt) + 1;
    assert(N >= 2 && abs((N-1)*dt-T) < 1e-10, 'T must be a positive multiple of dt.')
    useLQR = false;
    isLQR = false(1,N-1);
    XOUT = zeros(obj.m,N);
    UOUT = zeros(obj.n,N-1);
    XOUT(:,1) = x0;
    xk = x0;

    % Energy-based control gains. a is the desired acceleration of the cart.
    ke = 7;
    kp = 1;
    kd = 1;
    Egoal = 1;

    for k = 1:N-1
        kick = k==1 && options.kick;
        if ~kick && abs(xk(2)-xgoal(2)) < options.angleLimit && ...
                abs(xk(4)-xgoal(4)) < options.speedLimit
            useLQR = true;
        end
        isLQR(k) = useLQR;
        if useLQR
            uk = -K*(xk - xgoal);
        else
            if kick
                a = 0.1;
            else
                E = 0.5*xk(4)^2-cos(xk(2));
                eE = E - Egoal;
                a = ke*xk(4)*cos(xk(2))*eE - kp*xk(1) - kd*xk(3);
            end
            uk = (2-cos(xk(2))^2)*a-sin(xk(2))*cos(xk(2))-(xk(4)^2)*sin(xk(2));
        end
        xk = lab.cartpole.dynamics_dt_euler(@lab.cartpole.cartpole_ct,xk,uk,obj,dt);
        assert(all(isfinite(xk)), 'Swing-up diverged at step %d.',k)
        % Balance to the end, even if we reach the tolerance early.
        XOUT(:,k+1) = xk;
        UOUT(k) = uk;
    end
end
