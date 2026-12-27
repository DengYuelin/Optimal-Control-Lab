function [xnext,A,B] = dynamics_dt_rk4(f, x, u, obj, dt)
    % DYNAMICS_DT_RK4   Zero-order hold. Use the same u at every stage.
    % Forward simulations only need xnext. In the backward pass we also
    % differentiate the complete RK4 map with respect to [x;u].
    if nargout == 1
        k1 = dt * f(x,      u, obj);
        k2 = dt * f(x+k1/2, u, obj);
        k3 = dt * f(x+k2/2, u, obj);
        k4 = dt * f(x+k3,   u, obj);
    elseif any(strcmp(func2str(f),{'lab.cartpole.cartpole_ct','lab.cartpole.dynamics_ct'}))
        % E selects the state columns. e selects the held force.
        E = [eye(4),zeros(4,1)];
        e = [0 0 0 0 1];
        [r,A1,B1] = f(x,u,obj);
        k1 = dt*r;
        D1 = dt*(A1*E+B1*e);
        [r,A2,B2] = f(x+k1/2,u,obj);
        k2 = dt*r;
        D2 = dt*(A2*(E+D1/2)+B2*e);
        [r,A3,B3] = f(x+k2/2,u,obj);
        k3 = dt*r;
        D3 = dt*(A3*(E+D2/2)+B3*e);
        [r,A4,B4] = f(x+k3,u,obj);
        k4 = dt*r;
        D4 = dt*(A4*(E+D3)+B4*e);
        Fk = E + (D1 + 2*D2 + 2*D3 + D4)/6;
        A = Fk(:,1:4);
        B = Fk(:,5);
    else
        % Also accept a custom continuous dynamics handle with one output.
        xnext = lab.cartpole.dynamics_dt_rk4(f,x,u,obj,dt);
        Fk = zeros(4,5);
        s = [x;u];
        for i = 1:5
            d = zeros(5,1);
            d(i) = 1e-5*max(1,abs(s(i)));
            sp = s+d; sm = s-d;
            Fk(:,i) = (lab.cartpole.dynamics_dt_rk4(f,sp(1:4),sp(5),obj,dt) ...
                     - lab.cartpole.dynamics_dt_rk4(f,sm(1:4),sm(5),obj,dt))/(2*d(i));
        end
        A = Fk(:,1:4);
        B = Fk(:,5);
        return
    end
    xnext = x + (k1 + 2*k2 + 2*k3 + k4)/6;
end
