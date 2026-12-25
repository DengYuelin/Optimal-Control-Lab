function obj_real = test_plant()
    % TEST_PLANT   Only the simulator and explicit benchmarks use this model.
    obj_real = lab.cartpole.nominal_model();
    obj_real.l = 1.3;
end
