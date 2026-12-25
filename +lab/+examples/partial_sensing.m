function [cases,design] = partial_sensing()
    % PARTIAL_SENSING   Can a position encoder replace a velocity sensor?
    % Use run_experiments(1:100,lab.examples.partial_sensing()) for a batch.
    m = 1; dt = 0.05;
    obj = lab.systems.double_integrator(m,dt);
    A = obj.A; B = obj.B;
    Q = diag([16 1]); R = 0.25;
    [K,P] = lab.control.discrete_lqr(A,B,Q,R);

    %% 1. Keep the force noise. Measure position alone.
    p = lab.problem_setup(obj,[0;0],round(4/dt),Q,R,P);
    p.forceStd = 0.65;
    p.Hsensor = [1 0];
    p.sensorStd = 0.04;
    p.sensorBias = 0;
    % Only the initial velocity is known independently. The first position
    % reading contains the fixed sensor offset, with no random error.
    initial = @(z) [z;0];
    W = B*p.forceStd^2*B';
    V = p.sensorStd^2;
    f = struct('A',A,'B',B,'H',p.Hsensor,'W',W,'V',V);
    difference = struct('source',"difference",'initial',initial);
    observer = struct('source',"kalman",'initial',initial,'filter',f);
    kf = lab.feedback("Kalman",K,observer);
    policies = [lab.feedback("State LQR",K),...
        lab.feedback("Difference",K,difference),kf];
    cases(1) = struct('name',"Position only",'problem',p,'policies',policies);

    %% 2. Is the meter offset distinguishable from an initial displacement?
    % Reuse the same observer and the same draws. Neither observer is
    % told where the cart starts or how much offset the sensor adds.
    biased = p;
    biased.sensorBias = 0.15;
    displaced = p;
    displaced.x0(1) = biased.sensorBias;
    cases(2) = struct('name',"Encoder bias",'problem',biased,'policies',kf);
    cases(3) = struct('name',"Displaced cart",'problem',displaced,'policies',kf);

    H = p.Hsensor;
    Ha = [H 1];
    Aa = blkdiag(A,1);
    design = struct('K',K,'P',P,'filter',f,'O',[H; H*A],...
        'Oa',[Ha; Ha*Aa; Ha*Aa^2]);
end
