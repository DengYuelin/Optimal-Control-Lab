classdef TestExecution < matlab.unittest.TestCase
    % Test the plant separately from the estimator and the controller.
    % The short horizons let us check every force against a hand calculation.
    properties (Constant)
        plant = struct('mc',1,'mp',1,'g',1,'l',1.3,'m',4,'n',1)
        x0 = [0.1; 0.3; -0.4; 0.2]
        dt = 0.05
        tol = 1e-12
    end

    methods (TestClassSetup)
        function useCartpoleFolder(testCase)
            src = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(src));
        end
    end

    methods (TestMethodSetup)
        function isolatePlantAndNoise(testCase)
            state = rng;
            testCase.addTeardown(@() rng(state));
            rng(16748,'twister');
        end
    end

    methods (Test)
        function deterministicStepConsumesNoRandomNumbers(t)
            before = rng;
            expected = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,t.x0,-1,t.plant,t.dt);

            [x,z,kick] = lab.cartpole.take_real_step(t.x0,-1);

            t.verifyEqual(x,expected,AbsTol=t.tol)
            t.verifyEqual(z,x,AbsTol=t.tol)
            t.verifyEqual(kick,0,AbsTol=t.tol)
            t.verifyEqual(rng,before)
        end

        function sixArgumentCallIncludesBiasWithoutAnimation(t)
            expected = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,t.x0,3,t.plant,t.dt);

            x = lab.cartpole.take_real_step(t.x0,1,t.dt,false,false,true);

            t.verifyEqual(x,expected,AbsTol=t.tol)
        end

        function calibratedChannelIsSharedAcrossPlants(t)
            model = lab.cartpole.nominal_model();
            [~,~,opts.forceMap] = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,[0;pi;0;0],0,model,t.dt);
            nominal = lab.cartpole.noise_factor(t.x0,2,model,t.dt,opts);
            actual = lab.cartpole.noise_factor(t.x0,2,t.plant,t.dt,opts);
            t.verifyEqual(actual,nominal)
        end

        function forceErrorScalesWithCommandOnly(t)
            opts = struct('bias',1,'processStd',0.003,'forceStd',0.2,'sensorStd',0.4);
            u = -2;
            state = rng;
            xi = randn(5,1);
            eta = randn(4,1);
            rng(state)
            meanX = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,t.x0,u+opts.bias,t.plant,t.dt);
            [~,~,B0] = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,[0;pi;0;0],0,t.plant,t.dt);
            expectedKick = opts.forceStd * u * xi(5);
            expectedX = meanX + opts.processStd * xi(1:4) + B0 * expectedKick;

            [x,z,kick] = lab.cartpole.take_real_step(t.x0,u,t.dt,true,true,true,false,opts);

            t.verifyEqual(kick,expectedKick,AbsTol=t.tol)
            t.verifyEqual(x,expectedX,AbsTol=t.tol)
            t.verifyEqual(z,expectedX+opts.sensorStd*eta,AbsTol=t.tol)
        end

        function processOnlyUsesFiveDraws(t)
            state = rng;
            xi = randn(5,1);
            expectedRng = rng;
            rng(state)
            meanX = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,t.x0,0,t.plant,t.dt);

            [x,z,kick] = lab.cartpole.take_real_step(t.x0,0,t.dt,true,false);

            t.verifyEqual(x,meanX+0.001*xi(1:4),AbsTol=t.tol)
            t.verifyEqual(kick,0,AbsTol=t.tol)
            t.verifyEqual(z,x,AbsTol=t.tol)
            t.verifyEqual(rng,expectedRng)
        end

        function replayUsesTheAcceptedForcesOnce(t)
            Ug = [2 -1];
            x2 = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,t.x0,Ug(1),t.plant,t.dt);
            x3 = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,x2,Ug(2),t.plant,t.dt);
            Xg = [t.x0 x2 x3];

            [X,U,Z,Xfbk,kick] = lab.cartpole.execute_policy(Xg,Ug,ones(1,4,2),t.plant);

            t.verifyEqual(X,Xg,AbsTol=t.tol)
            t.verifyEqual(U,Ug,AbsTol=t.tol)
            t.verifyEqual(Z,X,AbsTol=t.tol)
            t.verifyEqual(Xfbk,X,AbsTol=t.tol)
            t.verifyEqual(kick,[0 0],AbsTol=t.tol)
        end

        function rawFeedbackUsesTheLatestMeasurement(t)
            opts = struct('mnoise',true);
            K = repmat([1 2 3 4],1,1,2);
            state = rng;
            eta = randn(4,1);
            rng(state)
            x2 = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,t.x0,2,t.plant,t.dt);
            z2 = x2 + 0.1*eta;
            Xg = [t.x0 x2 zeros(4,1)];

            [X,U,Z,Xfbk] = lab.cartpole.execute_policy(Xg,[2 1],K,t.plant,t.dt,opts);

            t.verifyEqual(X(:,2),x2,AbsTol=t.tol)
            t.verifyEqual(Z(:,1:2),[t.x0 z2],AbsTol=t.tol)
            t.verifyEqual(Xfbk,Z,AbsTol=t.tol)
            t.verifyEqual(U,[2 1+K(:,:,2)*(z2-x2)],AbsTol=t.tol)
        end

        function ekfUsesNominalModelAndProcessCovariance(t)
            % A mismatched pole and a steady push affect the true motion.
            % The filter sees their effect only through the observation.
            model = t.plant;
            model.l = 1;
            opts = struct('ekf',true,'mnoise',true,'pnoise',true, ...
                'disturbance',true,'forceStd',0.4,'processStd',0.02);
            u = 3;
            xp = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,t.x0,u,model,t.dt);
            D = lab.cartpole.noise_factor(t.x0,u,model,t.dt,opts);
            Pp = D*D' + 0.01^2*eye(4);
            Ke = Pp/(Pp + 0.1^2*eye(4));
            K = repmat([0 1 0 -2],1,1,2);

            [~,U,Z,Xfbk] = lab.cartpole.execute_policy([t.x0 xp xp],[u 0],K,model,t.dt,opts);

            xm = xp + Ke*(Z(:,2)-xp);
            t.verifyEqual(Xfbk(:,2),xm,AbsTol=t.tol)
            t.verifyEqual(U(2),K(:,:,2)*(xm-xp),AbsTol=t.tol)
        end

        function ekfPropagatesPosteriorToSecondSample(t)
            % The first prior variance is 0.0025. With V=0.01*I, the
            % posterior is 0.002*I. The second update must carry it over.
            opts = struct('ekf',true,'mnoise',true,'modelStd',0.05);
            Xg = zeros(4,3);

            [~,~,Z,Xfbk] = lab.cartpole.execute_policy(Xg,[0 0],zeros(1,4,2),t.plant,t.dt,opts);

            xm = 0.2*Z(:,2);
            [xp,A] = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,xm,0,t.plant,t.dt);
            Pp = 0.002*(A*A') + 0.0025*eye(4);
            Ke = Pp/(Pp+0.01*eye(4));
            t.verifyEqual(Xfbk(:,2),xm,AbsTol=t.tol)
            t.verifyEqual(Xfbk(:,3),xp+Ke*(Z(:,3)-xp),AbsTol=t.tol)
        end

        function zeroSensorVarianceGivesExactFeedback(t)
            opts = struct('ekf',true,'mnoise',true,'sensorStd',0, ...
                'modelStd',0,'disturbance',true);

            [X,~,Z,Xfbk] = lab.cartpole.execute_policy(zeros(4,2),0,zeros(1,4),t.plant,t.dt,opts);

            t.verifyEqual(Xfbk,X,AbsTol=t.tol)
            t.verifyEqual(Z,X,AbsTol=t.tol)
        end

        function invalidCommandLeavesUnexecutedSuffixMissing(t)
            [X,U,Z,Xfbk,kick] = lab.cartpole.execute_policy(zeros(4,4),[0 NaN 1], ...
                zeros(1,4,3),t.plant);

            t.verifyEqual(X(:,1:2),zeros(4,2),AbsTol=t.tol)
            t.verifyTrue(all(isnan([X(:,3:end) Z(:,3:end) Xfbk(:,3:end)]),'all'))
            t.verifyTrue(all(isnan([U(2:end) kick(2:end)])))
        end

        function rejectsAnExtraTerminalCommand(t)
            t.verifyError(@() lab.cartpole.execute_policy(zeros(4,3),zeros(1,3), ...
                zeros(1,4,2),t.plant),'execute_policy:Horizon')
        end

        function legacyIntegratorCallsMatchCurrentDynamics(t)
            xE = t.x0 + t.dt * lab.cartpole.dynamics_ct(t.x0,3,t.plant);
            xR = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.dynamics_ct,t.x0,3,t.plant,t.dt);

            xe = lab.cartpole.take_step(t.x0,1,t.plant,t.dt,"euler",0,0,2,false);
            xr = lab.cartpole.take_step(t.x0,1,t.plant,t.dt,"RK4",0,0,2,false);

            t.verifyEqual(xe,xE,AbsTol=t.tol)
            t.verifyEqual(xr,xR,AbsTol=t.tol)
        end
    end
end
