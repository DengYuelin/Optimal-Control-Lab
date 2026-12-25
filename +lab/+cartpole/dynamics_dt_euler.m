function xnext = dynamics_dt_euler(f, x, u, obj, dt)
    xnext = x + dt * f(x, u, obj);
end
