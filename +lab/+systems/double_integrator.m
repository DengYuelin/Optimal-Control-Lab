function obj = double_integrator(m,dt)
    % DOUBLE_INTEGRATOR   Mass on a line. x = [position; velocity].
    % The applied input is a force in N, held over one sample.
    if nargin < 1, m = 1; end
    if nargin < 2, dt = 0.05; end
    validateattributes(m,{'double'},{'real','finite','scalar','positive'});
    validateattributes(dt,{'double'},{'real','finite','scalar','positive'});

    % First integrate vdot = u/m, then integrate the changing velocity.
    % Forward Euler would lose the force contribution to position.
    A = [1 dt; 0 1];
    B = [dt^2/2; dt]/m;
    obj.m = m;
    obj.dt = dt;
    obj.A = A;
    obj.B = B;
    obj.step = @(x,u) A*x + B*u;
end
