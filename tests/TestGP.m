classdef TestGP < matlab.unittest.TestCase
    %TESTGP Check the residual learner independently of policy optimization.
    methods (TestClassSetup)
        function addSourceFolder(testCase)
            source = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(source));
        end
    end

    methods (Test)
        function oneObservedCartpoleStep(testCase)
            % Reproduce the report's single observation. The prediction at
            % u=1.5 must use latent uncertainty, without adding motor noise.
            input = [0;0;0;0;1];
            residual = [0;0;0;0.011521416];
            settings = struct('signalStd',0.02*ones(4,1), ...
                'lengthScale',ones(5,1), 'noiseRatio',0.05, ...
                'jitter',0, 'optimize',false);
            gp = lab.cartpole.train_GP(input,residual,settings);
            query = [zeros(4,2); 1 1.5];
            [mu,sigma,Jmu,Jsigma] = lab.cartpole.predict_GP(gp,query);

            Gram = 0.02^2 + 0.001^2;
            k = 0.02^2 * [1,exp(-0.25)];
            expectedStd = sqrt(0.02^2 - k.^2/Gram);
            testCase.verifyEqual(mu, residual*(k/Gram), AbsTol=1e-14);
            testCase.verifyEqual(sigma, ones(4,1)*expectedStd, AbsTol=1e-14);
            testCase.verifyEqual(Jmu(4,5,2), -residual(4)*k(2)/Gram, AbsTol=1e-14);
            testCase.verifyEqual(Jsigma(4,5,2), k(2)^2/(Gram*expectedStd(2)), AbsTol=1e-14);
            testCase.verifyEqual(gp.observationStd, 0.001*ones(4,1), AbsTol=1e-15);
        end

        function compareToGaussianConditioning(testCase)
            % Compute the conditional distribution directly on tiny
            % matrices. Each output has its own physical signal scale.
            [S,Y,opts,query] = smallExample();
            gp = lab.cartpole.train_GP(S,Y,opts);
            [mu,sigma] = lab.cartpole.predict_GP(gp,query);
            scaledTrain = S ./ opts.lengthScale;
            scaledTest = query ./ opts.lengthScale;
            K = correlation(scaledTrain,scaledTrain);
            Gram = K + (opts.noiseRatio^2+opts.jitter)*eye(size(K));
            k = correlation(scaledTrain,scaledTest);
            weights = Gram \ k;
            conditional = correlation(scaledTest,scaledTest) - k'*weights;
            testCase.verifyEqual(mu,Y*weights,AbsTol=1e-12);
            testCase.verifyEqual(sigma,opts.signalStd*sqrt(diag(conditional))',AbsTol=1e-12);
        end

        function gradientsMatchCentralDifferences(testCase)
            % Five simultaneous perturbations check the four state columns
            % and the force column. The same fitted GP is used on both sides.
            [S,Y,opts,query] = smallExample();
            gp = lab.cartpole.train_GP(S,Y,opts);
            x = query(:,2);
            h = 1e-5;
            [~,~,Jmu,Jsigma] = lab.cartpole.predict_GP(gp,x);
            [muPlus,sigmaPlus] = lab.cartpole.predict_GP(gp,x+h*eye(5));
            [muMinus,sigmaMinus] = lab.cartpole.predict_GP(gp,x-h*eye(5));
            testCase.verifyEqual(Jmu,(muPlus-muMinus)/(2*h),AbsTol=2e-9);
            testCase.verifyEqual(Jsigma,(sigmaPlus-sigmaMinus)/(2*h),AbsTol=2e-9);
        end

        function batchAndSingleQueryAgree(testCase)
            [S,Y,opts,query] = smallExample();
            gp = lab.cartpole.train_GP(S,Y,opts);
            [mu,sigma,Jmu,Jsigma] = lab.cartpole.predict_GP(gp,query);
            [oneMu,oneStd,oneJmu,oneJstd] = lab.cartpole.predict_GP(gp,query(:,2));

            testCase.verifySize(Jmu,[4,5,3]);
            testCase.verifySize(Jsigma,[4,5,3]);
            testCase.verifyEqual(mu,lab.cartpole.predict_GP(gp,query),AbsTol=1e-13);
            testCase.verifyEqual(oneMu,lab.cartpole.predict_GP(gp,query(:,2)),AbsTol=1e-13);
            testCase.verifyEqual(mu(:,2),oneMu,AbsTol=1e-13);
            testCase.verifyEqual(sigma(:,2),oneStd,AbsTol=1e-13);
            testCase.verifyEqual(Jmu(:,:,2),oneJmu,AbsTol=1e-13);
            testCase.verifyEqual(Jsigma(:,:,2),oneJstd,AbsTol=1e-13);
        end

        function farFromDataRecoversSimulatorPrior(testCase)
            [S,Y,opts] = smallExample();
            gp = lab.cartpole.train_GP(S,Y,opts);
            [mu,sigma,Jmu,Jsigma] = lab.cartpole.predict_GP(gp,100*ones(5,1));
            testCase.verifyEqual(mu,zeros(4,1),AbsTol=1e-15);
            testCase.verifyEqual(sigma,opts.signalStd,AbsTol=1e-15);
            testCase.verifyEqual(Jmu,zeros(4,5),AbsTol=1e-15);
            testCase.verifyEqual(Jsigma,zeros(4,5),AbsTol=1e-15);
        end

        function repeatedTransitionsUseObservationNoise(testCase)
            % Two observations at one input act like their average with
            % half the observation variance.
            opts = struct('signalStd',ones(4,1),'optimize',false, ...
                'noiseRatio',0.2,'jitter',0);
            gp = lab.cartpole.train_GP(zeros(5,2),[ones(4,1),3*ones(4,1)],opts);
            [mu,sigma] = lab.cartpole.predict_GP(gp,zeros(5,1));
            ratio = 0.2^2/2;
            testCase.verifyEqual(mu,2/(1+ratio)*ones(4,1),AbsTol=1e-13);
            testCase.verifyEqual(sigma,sqrt(ratio/(1+ratio))*ones(4,1),AbsTol=1e-13);
        end

        function clippedStandardDeviationHasZeroSlope(testCase)
            opts = struct('signalStd',(1:4)', 'lengthScale',ones(5,1), ...
                'noiseRatio',0,'jitter',0,'sigmaFloor',0.1,'optimize',false);
            gp = lab.cartpole.train_GP(zeros(5,1),ones(4,1),opts);
            [~,sigma,~,Jsigma] = lab.cartpole.predict_GP(gp,[0;0;0;0;0.02]);
            testCase.verifyEqual(sigma,0.1*opts.signalStd,AbsTol=1e-14);
            testCase.verifyEqual(Jsigma,zeros(4,5),AbsTol=1e-14);
        end

        function deterministicLengthScaleSearch(testCase)
            [S,Y] = smallExample();
            first = lab.cartpole.train_GP(S,Y);
            second = lab.cartpole.train_GP(S,Y);
            testCase.verifyGreaterThan(first.logLikelihood,first.initialLogLikelihood);
            testCase.verifyEqual(first.lengthScale,second.lengthScale,AbsTol=1e-13);
            testCase.verifyEqual(first.logLikelihood,second.logLikelihood,AbsTol=1e-12);
        end

        function rejectsUnpairedTransitions(testCase)
            testCase.verifyError(@() lab.cartpole.train_GP(zeros(5,2),zeros(4,3)), ...
                'cartpole:GP:SampleCount');
        end
    end
end

function [S,Y,opts,query] = smallExample()
    % Distinct input and output scales expose accidental transpositions
    % and derivatives taken in normalized instead of physical coordinates.
    t = -1:0.25:1;
    S = [t; sin(t); t.^2; cos(2*t); t.^3];
    Y = [0.03*t; 0.04*t.^2; 0.2*sin(t); 0.8*cos(t)];
    query = S(:,[2,5,7]) + [0.05;0.12;-0.03;0.1;0.25];
    opts = struct('lengthScale',[2;0.7;0.9;1.2;1.6], ...
        'signalStd',[0.03;0.04;0.2;0.8],'noiseRatio',0.12, ...
        'jitter',1e-9,'optimize',false);
end

function K = correlation(X,Z)
    % Independent check via ||x-z||^2 = x'*x + z'*z - 2*x'*z.
    K = exp(-(sum(X.^2,1)' + sum(Z.^2,1) - 2*X'*Z));
end
