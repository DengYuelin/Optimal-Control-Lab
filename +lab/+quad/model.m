function m = model()
    % MODEL   Teaching vehicle in SI. Body axes point forward, left and up.
    m.mass = 1;
    m.g = 9.81;
    % Body-frame principal moments [Jxx; Jyy; Jzz] in kg m^2.
    m.inertia = [0.012;0.012;0.022];
    m.arm = 0.18;
    m.yawLever = 0.015;
    m.fmax = 4.5;
    m.maxTilt = deg2rad(35);
    m.radius = 0.35;
    % Motors at +x, +y, -x, -y. Roll moment is y*f, pitch is -x*f.
    m.mix = [ones(1,4);m.arm*[0 1 0 -1];m.arm*[-1 0 1 0];m.yawLever*[1 -1 1 -1]];
    m.hover = ones(4,1)*m.mass*m.g/4;
    % First sample x_1 = [p_W; q_WB (scalar first); v_W; omega_B].
    m.x0 = [0;0;1;1;zeros(9,1)];
end
