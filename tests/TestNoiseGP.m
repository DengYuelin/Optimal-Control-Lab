classdef TestNoiseGP < matlab.unittest.TestCase
    % Learn conditional process scatter using only [x;u] and step residuals.
    properties (Access=private)
        syntheticModel
    end

    methods (TestClassSetup)
        function fitSyntheticNoise(t)
            src = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(src));
            [S,Y] = syntheticData();
            t.syntheticModel = lab.cartpole.train_noise_GP(S,Y);
        end
    end

    methods (Test)
        function bootstrapHasNoHiddenNoise(t)
            [D,Du] = lab.cartpole.predict_noise_GP([],[-8 0 4]);
            t.verifyEqual(D,zeros(4,4,3),AbsTol=1e-15)
            t.verifyEqual(Du,zeros(4,4,3),AbsTol=1e-15)
        end

        function oneBinLogBiasAndWeight(t)
            % At u=0 the scalar kernel is 4. Eight orthogonal samples
            % yield exact empirical variances. The correction depends on
            % psi(4) and psi_1(4), here computed from the harmonic sums.
            signs = hadamard(8);
            Y = (0.01:0.01:0.04)'.*signs(2:5,:);
            model = lab.cartpole.train_noise_GP(zeros(5,8),Y);
            D = lab.cartpole.predict_noise_GP(model,0);
            correction = log(4) - sum(1./(1:3)) + 0.5772156649015329;
            weight = 4/(4 + pi^2/6 - sum(1./(1:3).^2) + 1e-10);

            t.verifyEqual(D*D',exp(weight*correction)*(Y*Y'/8),AbsTol=1e-14)
        end

        function recoverCorrelationsAndDecreasingVariance(t)
            % The new disturbance moves all four states together and gets
            % smaller as the command grows. Neither query is a training force.
            D = lab.cartpole.predict_noise_GP(t.syntheticModel,[0.6 5]);
            low = D(:,:,1)*D(:,:,1)';
            high = D(:,:,2)*D(:,:,2)';
            Wlow = syntheticCovariance(0.6);
            Whigh = syntheticCovariance(5);

            t.verifyLessThan(norm(low-Wlow,'fro')/norm(Wlow,'fro'),0.08)
            t.verifyLessThan(norm(high-Whigh,'fro')/norm(Whigh,'fro'),0.08)
            t.verifyGreaterThan(low(1,4),0)
            t.verifyGreaterThan(min(eig(high)),0)
            t.verifyGreaterThan(trace(low),3*trace(high))
        end

        function heldOutTransitionCannotFitItself(t)
            % The other four transitions are stationary with H=0. When
            % sample 1 is held out, its entire residual survives the fit.
            [obj,h] = lab.cartpole.nominal_model();
            S = zeros(5,5);
            S(5,1) = 4;
            Y = lengthResidual(S,obj,h);
            model = lab.cartpole.train_noise_GP(S,Y,obj,h);

            t.verifyEqual(model.count,5)
            t.verifyGreaterThan(norm(Y(:,1)),1e-3)
            t.verifyEqual(model.pooled,Y(:,1)*Y(:,1)'/5,AbsTol=1e-14)
        end

        function repeatableLengthErrorIsRemoved(t)
            % An error in the span of the drift regressors should leave
            % almost no scatter apart from the small ridge penalty.
            t.addTeardown(@rng,rng);
            rng(381,'twister')
            [obj,h] = lab.cartpole.nominal_model();
            S = randn(5,100);
            Y = lengthResidual(S,obj,h);
            model = lab.cartpole.train_noise_GP(S,Y,obj,h);
            raw = mean(sum(Y.^2,1));

            t.verifyGreaterThan(raw,1e-6)
            t.verifyLessThan(trace(model.pooled),1e-6*raw)
        end

        function deterministicLimitIsFinite(t)
            model = lab.cartpole.train_noise_GP(zeros(5,5),zeros(4,5));
            [D,Du] = lab.cartpole.predict_noise_GP(model,0);

            t.verifyEqual(model.pooled,zeros(4),AbsTol=1e-16)
            t.verifyTrue(all(isfinite(D),'all'))
            t.verifyLessThan(norm(D,'fro'),1e-7)
            t.verifyEqual(Du,zeros(4),AbsTol=1e-14)
        end

        function evenFactorsAndOddSlopes(t)
            [D,Du] = lab.cartpole.predict_noise_GP(t.syntheticModel,[-2 0 2]);
            [one,slope] = lab.cartpole.predict_noise_GP(t.syntheticModel,2);

            t.verifySize(D,[4 4 3])
            t.verifySize(Du,[4 4 3])
            t.verifyEqual(D(:,:,3),one,AbsTol=1e-13)
            t.verifyEqual(D(:,:,1),one,AbsTol=1e-13)
            t.verifyEqual(Du(:,:,3),slope,AbsTol=1e-13)
            t.verifyEqual(Du(:,:,1),-slope,AbsTol=1e-13)
            t.verifyEqual(Du(:,:,2),zeros(4),AbsTol=1e-13)
        end

        function factorDerivativeMatchesFiniteDifferences(t)
            u = [-3.1 -0.7 0.2 1.5];
            h = 1e-5;
            [~,Du] = lab.cartpole.predict_noise_GP(t.syntheticModel,u);
            plus = lab.cartpole.predict_noise_GP(t.syntheticModel,u+h);
            minus = lab.cartpole.predict_noise_GP(t.syntheticModel,u-h);

            t.verifyGreaterThan(norm(Du(:)),1e-4)
            t.verifyEqual(Du,(plus-minus)/(2*h),AbsTol=1e-9)
        end

        function clippedLogVarianceHasZeroDerivative(t)
            model = t.syntheticModel;
            model.alpha(:) = 100;
            [D,Du] = lab.cartpole.predict_noise_GP(model,1);

            t.verifyEqual(D*D',exp(9)*model.pooled,AbsTol=1e-10)
            t.verifyEqual(Du,zeros(4),AbsTol=1e-14)
        end
    end
end

function [S,Y] = syntheticData()
    % Balanced orthogonal signs give identity second moment in every
    % group of eight. Each of the five folds sees two groups per force.
    u = repelem(sqrt(expm1(2*(0.09:0.18:1.89))),80);
    S = [zeros(4,numel(u));u];
    signs = hadamard(8);
    draws = repmat(signs(2:5,:),1,numel(u)/8);
    Y = (hadamard(4)/2)*(syntheticStd(u).*draws);
end

function W = syntheticCovariance(u)
    V = hadamard(4)/2;
    W = V*diag(syntheticStd(u).^2)*V';
end

function s = syntheticStd(u)
    s = [0.022*(1+u.^2).^(-0.3); [0.004;0.003;0.002]*ones(size(u))];
end

function Y = lengthResidual(S,obj,h)
    longer = obj;
    longer.l = 1.1*obj.l;
    Y = zeros(4,size(S,2));
    for i = 1:size(S,2)
        x = S(1:4,i);
        u = S(5,i);
        Y(:,i) = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,x,u,longer,h) ...
               - lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,x,u,obj,h);
    end
end
