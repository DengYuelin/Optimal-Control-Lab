function xnext = dynamics_dt_euler(f, x, u, obj, dt)
    % DYNAMICS_DT_EULER   Advance one explicit Euler step under constant force.
    % x = [p; theta; v; omega], u in N and dt in s. Compare dynamics_dt_rk4.
    xnext = x + dt * f(x, u, obj);
end
