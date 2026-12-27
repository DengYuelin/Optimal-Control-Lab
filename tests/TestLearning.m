classdef TestLearning < matlab.unittest.TestCase
    % Integration checks for learned dynamics, gains and rollout data.
    properties (TestParameter)
        useVariance = struct('meanOnly',false,'meanAndVariance',true)
    end

    methods (TestClassSetup)
        function useCartpoleFolder(t)
            src = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(src));
        end
    end

    methods (TestMethodSetup)
        function isolatePlantAndNoise(t)
            state = rng;
            t.addTeardown(@() rng(state));
        end
    end

    methods (Test)
        function labelTheExecutedStateAndForce(t)
            % At the first step the two pole lengths produce different
            % accelerations. At the next step use the observed x2, not a
            % two-step rollout of the uncorrected simulator.
            [obj,h] = lab.cartpole.nominal_model();
            [X,U] = lab.cartpole.execute_policy(zeros(4,3),[1 -0.5],zeros(1,4,2),obj,h);
            x2 = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,X(:,1),U(1),obj,h);
            x3 = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,X(:,2),U(2),obj,h);

            [S,Y] = lab.cartpole.collect_residuals(X,U,obj,h);

            t.verifyEqual(S,[X(:,1:2);U],AbsTol=1e-12)
            t.verifyEqual(Y,X(:,2:3)-[x2 x3],AbsTol=1e-12)
            t.verifyGreaterThan(Y(4,1),0.01)
        end

        function correctedDynamicsAndBackwardGains(t,useVariance)
            % One time step is enough to check the entire local quadratic.
            % Use finite differences of predictions, independent of the
            % analytic GP Jacobians that the planner uses internally.
            [obj,h] = lab.cartpole.nominal_model();
            opts = struct('processStd',0,'forceStd',0,'useVariance',useVariance);
            settings = struct('optimize',false,'lengthScale',ones(5,1), ...
                'signalStd',[0.02;0.04;0.07;0.09],'noiseRatio',0.1);
            gp = lab.cartpole.train_GP([0;0.4;0;0;0.6],[0.02;0.01;-0.03;0.04],settings);
            Xd = [0.1 0.2 -0.1 0.1; 0.1 0.2 0 0];

            [X,U,d,K,J,info] = lab.cartpole.Robust_iLQG(Xd,0.1,1,gp,opts);

            s = [X(:,1);U];
            [mu,sigma] = lab.cartpole.predict_GP(gp,s);
            [mp,sp] = lab.cartpole.predict_GP(gp,s + 1e-5*eye(5));
            [mm,sm] = lab.cartpole.predict_GP(gp,s - 1e-5*eye(5));
            [sim,A,B] = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,X(:,1),U,obj,h);
            F = [A B] + (mp-mm)/(2e-5);
            G = (sp-sm)/(2e-5);

            % With Pnext=100*I each independent GP standard deviation
            % contributes a row outer product. Isolate that term by
            % disabling both physical noise sources in this example.
            Qk = diag([100 100 100 100 1]) + 100*(F'*F + useVariance*(G'*G));
            q = [zeros(4,1);U] + 100*(F'*(X(:,2)-Xd(2,:)') + useVariance*(G'*sigma));
            expectedValue = J + 50*useVariance*sum(sigma.^2) - 0.5*q(5)^2/Qk(5,5);
            t.verifyGreaterThan(norm(mu),1e-3)
            t.verifyGreaterThan(norm(G(:,5)),1e-3)
            t.verifyEqual(X(:,2),sim+mu,AbsTol=1e-12)
            t.verifyEqual(K,-Qk(5,1:4)/Qk(5,5),AbsTol=1e-8)
            t.verifyEqual(d,-q(5)/Qk(5,5),AbsTol=1e-8)
            t.verifyEqual(info.localValue,expectedValue,AbsTol=1e-8)
        end

        function seededRoundsRepeatAndPreserveCallerRng(t)
            [Xd,Ud,opts] = shortTrial();
            before = rng;

            [X,U,~,K,gp,hist,data] = lab.cartpole.GP_iLQG(Xd,Ud,2,2,opts);
            after = rng;
            rng(195,'twister')
            [X2,U2,~,K2,~,hist2,data2] = lab.cartpole.GP_iLQG(Xd,Ud,2,2,opts);

            t.verifyEqual(after,before)
            t.verifyEqual(X2,X,AbsTol=1e-12)
            t.verifyEqual(U2,U,AbsTol=1e-12)
            t.verifyEqual(K2,K,AbsTol=1e-12)
            t.verifyEqual([hist2.rmse],[hist.rmse],AbsTol=1e-12)
            t.verifyEqual(data2.S,data.S,AbsTol=1e-12)
            t.verifyEqual(data2.Y,data.Y,AbsTol=1e-12)
            t.verifyEqual([hist.samples],[0 8 16])
            t.verifySize(data.S,[5 16])
            t.verifySize(data.Y,[4 16])
            t.verifySize(gp.inputs,[5 opts.maxPoints])
            t.verifyEmpty(hist(1).GP)
            t.verifyEqual(hist(end).K,K,AbsTol=1e-12)
        end

        function validationIsSeparateAndInputsAreMeasured(t)
            [Xd,Ud,opts] = shortTrial();
            [obj,h] = lab.cartpole.nominal_model();

            [~,~,~,~,~,hist,data] = lab.cartpole.GP_iLQG(Xd,Ud,2,1,opts);

            % Reproduce the two independent rolls of the initial policy.
            % Only the second one should appear in the training set.
            rng(opts.seedNumber,'twister')
            initial = hist(1);
            [Xv,Uv] = lab.cartpole.execute_policy(initial.X,initial.U,initial.K,obj,h,opts);
            [Xt,Ut] = lab.cartpole.execute_policy(initial.X,initial.U,initial.K,obj,h,opts);
            [~,Yv] = lab.cartpole.collect_residuals(Xv,Uv,obj,h);
            [S,Y] = lab.cartpole.collect_residuals(Xt,Ut,obj,h);
            t.verifyEqual(data.S,S,AbsTol=1e-12)
            t.verifyEqual(data.Y,Y,AbsTol=1e-12)
            t.verifyGreaterThan(norm(Y-Yv),1e-5)
            t.verifyEqual(initial.rmse,sqrt(mean(Yv.^2,2)),AbsTol=1e-12)
        end

        function previousSamplesSurviveRefitting(t)
            [Xd,Ud,opts] = shortTrial();
            opts.data.S = [zeros(4,2);1 -1];
            opts.data.Y = [zeros(3,2);0.01 -0.01];

            [~,~,~,~,~,hist,data] = lab.cartpole.GP_iLQG(Xd,Ud,1,1,opts);

            t.verifyEqual([hist.samples],[2 10])
            t.verifySize(hist(1).GP.inputs,[5 2])
            t.verifyEqual(data.S(:,1:2),opts.data.S,AbsTol=1e-12)
            t.verifyEqual(data.Y(:,1:2),opts.data.Y,AbsTol=1e-12)
        end
    end
end

function [Xd,Ud,opts] = shortTrial()
    % Nine states give eight training observations per rollout. A small
    % subset exercises the distinction between saved data and fit inputs.
    Xd = repmat([0 0.25 0 0],9,1);
    Ud = 0.2*ones(1,8);
    opts = struct('pnoise',true,'seedNumber',83,'tolerance',0, ...
        'maxPoints',5,'training',struct('optimize',false,'noiseRatio',0.15));
end
