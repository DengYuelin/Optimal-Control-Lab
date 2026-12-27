function [plant,Q,R,K,P] = cart_setup()
    % CART_SETUP   One plant and one stationary feedback for lessons 1.1-1.3.
    plant = lab.systems.double_integrator(1,0.05); % mass (kg), sample time (s)
    Q = diag([16 1]);                              % position, velocity
    R = 0.25;                                     % force
    [K,P] = lab.control.discrete_lqr(plant.A,plant.B,Q,R);
end
