function [cases,design] = double_integrator()
    % DOUBLE_INTEGRATOR   Change one assumption at a time.
    % Try modifying a weight, the deadline, or one noise level. All plant
    % settings live here. The common runner never designs a controller.
    m = 1; dt = 0.05;
    obj = lab.systems.double_integrator(m,dt);
    A = obj.A; B = obj.B;
    Q = diag([16 1]);
    R = 0.25;
    [Kc,Pc] = lab.control.continuous_lqr(m,Q,R);
    [K,P] = lab.control.discrete_lqr(A,B,Q,R);

    %% 1. Ideal regulation. Can a stationary mass return to zero by itself?
    % Evaluate the continuous gain at sample times and hold its commands.
    % Every trace below uses the same discrete plant and discrete score.
    H = round(4/dt);
    p = lab.problem_setup(obj,[1;0],H,Q,R,P);
    regulator = lab.feedback("LQR",K);
    cases(1) = experiment("regulation",p,[lab.feedback("Free drift",zeros(1,2)),...
        lab.feedback("Sampled CARE",Kc),regulator]);

    %% 2. A deadline. Charge both policies the same large terminal penalty.
    Hshort = round(0.8/dt);
    Qf = diag([400 25]);
    deadline = lab.problem_setup(obj,[1;0],Hshort,Q,R,Qf);
    [Kshort,Pshort] = lab.control.finite_lqr(A,B,Q,R,Qf,Hshort);
    cases(2) = experiment("deadline",deadline,[regulator,...
        lab.feedback("Finite LQR",Kshort)]);

    %% 3. A moving goal. Both policies see the reference state and gains.
    % Apply +1 N then -1 N to produce an EXACTLY feasible reference.
    % Only the second policy adds the planned force to the feedback.
    track = lab.problem_setup(obj,[0;0],H,Q,R,P);
    n = round(1/dt);
    track.Uref(1:n) = 1;
    track.Uref(n+1:2*n) = -1;
    for k = 1:H
        track.Xref(:,k+1) = obj.step(track.Xref(:,k),track.Uref(:,k));
    end
    % On an LTI plant with Qf=P, the TVLQR recursion gives the same K
    % on every interval. Changing just the reference cannot change K.
    Ktrack = lab.control.finite_lqr(A,B,Q,R,P,H);
    noFeedforward = struct('feedforward',false);
    cases(3) = experiment("tracking",track,[lab.feedback("Feedback only",Ktrack,noFeedforward),...
        lab.feedback("TVLQR",Ktrack)]);

    %% 4. A steady unknown force. Integrate the position error only.
    push = lab.problem_setup(obj,[0;0],round(10/dt),Q,R,P);
    push.bias(push.tseq(1:end-1)>=1) = 1;
    C = [1 0];
    Ki = lab.control.integral_lqr(A,B,Q,R,C,dt,25);
    integral = struct('integrate',dt*C);
    cases(4) = experiment("bias",push,[regulator,lab.feedback("LQI",Ki,integral)]);

    %% 5. Independent zero-mean forces. Keep the gain fixed.
    % A process kick is held for dt seconds. There is no steady bias.
    clean = lab.problem_setup(obj,[0;0],H,Q,R,P);
    noisy = clean;
    noisy.forceStd = 0.65;
    W = (B*noisy.forceStd)*(B*noisy.forceStd)';
    cases(5) = experiment("process",[clean noisy],...
        [lab.feedback("LQR clean",K),lab.feedback("LQR noisy",K)]);

    %% 6. Now also corrupt the measurements. Change only the feedback source.
    sensors = noisy;
    sensors.sensorStd = [0.04;0.18];
    filter = struct('A',A,'B',B,'W',W,'V',diag(sensors.sensorStd.^2));
    raw = struct('source',"raw");
    filtered = struct('source',"kalman",'filter',filter);
    cases(6) = experiment("sensors",sensors,[lab.feedback("State LQR",K),...
        lab.feedback("Raw LQR",K,raw),lab.feedback("LQG",K,filtered)]);

    % Collect the quantities you can compare to hand calculations.
    design = struct('Kc',Kc,'Pc',Pc,'K',K,'P',P,'Kshort',Kshort,...
        'Pshort',Pshort,'Ktrack',Ktrack,'Ki',Ki,'W',W,...
        'predictedOffset',push.bias(end)/K(1),...
        'expectedProcessCost',0.5*H*trace(P*W));
end

function out = experiment(name,problem,policies)
    out = struct('name',name,'problem',problem,'policies',policies);
end
