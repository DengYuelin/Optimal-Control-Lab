classdef TestNoiseLearning < matlab.unittest.TestCase
    % Check the information boundary as well as the actual solver math.
    methods (TestClassSetup)
        function useCartpoleFolder(t)
            src = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(src));
        end
    end

    methods (Test)
        function rejectPlantOptions(t)
            bad = struct('forceStd',0.05);
            t.verifyError(@() lab.cartpole.GP_iLQG(zeros(9,4),zeros(1,8),1,1,bad,@mockPlant),...
                'cartpole:learning:PlantOptions')
        end

        function bootstrapAndDataBoundary(t)
            % The callback has no noise_factor, no global state and no
            % exact reset queries. Its random outputs can be replayed here.
            t.addTeardown(@rng,rng);
            reference = repmat([0 0.2 0 0],9,1);
            Uref = 0.3*ones(1,8);
            opts = struct('seedNumber',498,'maxPoints',6,'tolerance',0);
            before = rng;
            [~,~,~,~,~,hist,data] = lab.cartpole.GP_iLQG(reference,Uref,2,2,opts,@mockPlant);
            after = rng;
            [X0,U0,~,K0] = lab.cartpole.iLQR(@lab.cartpole.cartpole_ct,reference,Uref,2);
            rng(498,'twister')
            [Xv,Uv] = mockPlant(X0,U0,K0);
            [Xt,Ut] = mockPlant(X0,U0,K0);
            [obj,h] = lab.cartpole.nominal_model();
            [S,Y] = lab.cartpole.collect_residuals(Xt,Ut,obj,h);
            [~,Yv] = lab.cartpole.collect_residuals(Xv,Uv,obj,h);
            independent = lab.cartpole.train_noise_GP(S,Y,obj,h);

            t.verifyEqual(after,before)
            t.verifyEqual(hist(1).K,K0,AbsTol=1e-12)
            t.verifyEmpty(hist(1).noiseGP)
            t.verifyEqual(data.S(:,1:8),S,AbsTol=1e-12)
            t.verifyEqual(data.Y(:,1:8),Y,AbsTol=1e-12)
            t.verifyGreaterThan(norm(Y-Yv),1e-4)
            t.verifyEqual(hist(2).noiseGP.pooled,independent.pooled,AbsTol=1e-13)
            t.verifyEqual(hist(end).noiseGP.count,16)
            t.verifySize(hist(end).GP.inputs,[5 6])
        end

        function checkGainAndSearchWithUnknownNoise(t)
            % Poison every known physical noise parameter. Neither the
            % backward pass nor backtracking may use a baseline noise term.
            model = struct('ell',0.7,'level',-5*ones(4,1),'V',eye(4),...
                'center',0.5,'alpha',[0.15 0.2 0.12 0.1]);
            options = struct('noiseGP',model,'forceMap',nan(4,1),...
                'forceStd',NaN,'processStd',NaN);
            target = repmat([0 pi 0 0],2,1);
            u0 = 1.5;
            [X,U,d,K,J,info] = lab.cartpole.Robust_iLQG(target,u0,1,[],options);
            [obj,h] = lab.cartpole.nominal_model();
            [~,A,B] = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,X(:,1),U,obj,h);
            D = lab.cartpole.predict_noise_GP(model,U);
            epsU = 1e-5;
            Du = (lab.cartpole.predict_noise_GP(model,U+epsU)-lab.cartpole.predict_noise_GP(model,U-epsU))/(2*epsU);
            Quu = 1+100*(B'*B+sum(Du.^2,'all'));
            q = U+100*(B'*(X(:,2)-target(2,:)')+sum(Du.*D,'all'));
            D0 = lab.cartpole.predict_noise_GP(model,u0);
            x2 = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,X(:,1),u0,obj,h);
            start = 0.5*u0^2+50*(sum((x2-target(2,:)').^2)+sum(D0.^2,'all'));
            finish = J+50*sum(D.^2,'all');

            t.verifyGreaterThan(info.alpha(1),0)
            t.verifyGreaterThan(norm(Du,'fro'),1e-4)
            t.verifyEqual(info.saving(1),start-finish,AbsTol=1e-10)
            t.verifyEqual(K,-100*B'*A/Quu,AbsTol=1e-8)
            t.verifyEqual(d,-q/Quu,AbsTol=1e-8)
            t.verifyEqual(info.localValue,finish-0.5*q^2/Quu,AbsTol=1e-8)
        end

        function exactCovarianceScoresZero(t)
            % An isotropic physical process is reproducible without a
            % motor channel. Equal Gaussian laws must have zero KL.
            [obj,h] = lab.cartpole.nominal_model();
            settings = struct('forceStd',0,'processStd',0.02);
            model = struct('ell',0.7,'level',log(0.02^2)*ones(4,1),'V',eye(4),...
                'center',0,'alpha',zeros(1,4),'pooled',0.02^2*eye(4));
            score = lab.cartpole.score_noise_GP(model,[zeros(4,4);-4 0 1 5],obj,h,settings);
            t.verifyEqual(score.count,[4;1;1;2])
            t.verifyEqual(score.learnedKL,zeros(4,1),AbsTol=1e-12)
            t.verifyEqual(score.pooledKL,zeros(4,1),AbsTol=1e-12)
        end
    end
end

function [X,U] = mockPlant(Xg,Ug,K)
    [obj,h] = lab.cartpole.nominal_model();
    X = Xg;
    U = Ug;
    for k = 1:numel(U)
        U(k) = Ug(k)+K(:,:,k)*(X(:,k)-Xg(:,k));
        X(:,k+1) = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,X(:,k),U(k),obj,h)+0.003*randn(4,1);
    end
end
