classdef TestRacingNoise < matlab.unittest.TestCase
    properties
        p
        d
        log
    end
    methods (TestClassSetup)
        function prepare(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root))
            t.p = lab.racing.scenario();
            t.d = lab.racing.noise_design(t.p);
            t.log = readtable(fullfile(root,'data','RCA2','observations','observations.csv'),...
                'TextType','string');
        end
    end
    methods (Test)
        function pairedTapes(t)
            a = lab.racing.noise_tape(t.d,"gaussian",2501,1000);
            b = lab.racing.noise_tape(t.d,"quiet",2501,215);
            t.verifyEqual(b,a(1:215,:))
            t.verifyNotEqual(b,lab.racing.noise_tape(t.d,"budget",2502,215))
            w = lab.racing.noise_tape(t.d,"white",2501,1000);
            c = lab.racing.noise_tape(t.d,"bias",2501,1000);
            t.verifyEqual(abs(w),c)
            t.verifyGreaterThan(std(w(:,6)),.019)
            t.verifyError(@() lab.racing.noise_tape(t.d,"bad",1,1),'lab:NoiseCase')
        end

        function independentCovarianceCheck(t)
            d = t.d;
            [A,B] = lab.racing.path_linearization(t.p,d.v,0);
            t.verifyEqual(d.search.scaleM(d.choice),[.10;.14],AbsTol=1e-12)
            % Independently sum squared impulse-response differences
            % from a unit steering perturbation, including direct feedthrough.
            for j = [1 d.choice]
                K = d.search{j,2:4};
                F = A-B*K;
                response = zeros(1,201);
                response(1) = 1;
                state = B;
                for k = 2:201
                    response(k) = -K*state;
                    state = F*state;
                end
                impulseRms = norm(diff([0 response]))*d.search.directRad(j)/sqrt(2);
                t.verifyEqual(impulseRms,d.search.closedRad(j),AbsTol=1e-10)
            end
        end

        function rejectLeakedOrMismatchedInputs(t)
            a = t.log(t.log.mode=="gaussian" & t.log.seed==2501,:);
            audit = @(x) lab.racing.noise_assess(x,t.p,t.d,"gaussian",2501);
            b = a;
            b.xObs(1:end-1) = b.x(1:end-1);
            t.verifyError(@() audit(b),'lab:NoisePacket')
            b = a;
            b.applied(2) = b.applied(2)+.01;
            t.verifyError(@() audit(b),'lab:NoiseActuator')
            b = a;
            b.acc(5) = b.acc(5)+.01;
            t.verifyError(@() audit(b),'lab:NoiseReplay')
        end

        function offlineExperiment(t)
            [r,fig] = chapter2_06('off');
            t.addTeardown(@() close(fig))
            y = r.summary;
            t.verifyEqual(height(y),13)
            t.verifyTrue(all(y.status=="finished"))
            t.verifyEqual(sum(y.ticks),2944)
            t.verifyLessThan(max(y.maxDiff),1e-6)
            t.verifyEqual(y.actuatorRad(y.mode=="actuator"),.04,AbsTol=1e-12)
            t.verifyEqual(y.observationCm(1:2),[0;0],AbsTol=1e-12)
            t.verifyGreaterThan(y.commandDiffRad(y.mode=="white"),...
                5*y.commandDiffRad(y.mode=="bias"))
            t.verifyTrue(all(y.commandDiffRad(y.mode=="budget")<y.commandDiffRad(y.mode=="gaussian")))
            t.verifyTrue(all(y.trueCm(y.mode=="budget")>y.trueCm(y.mode=="gaussian")))
            t.verifyEqual(nnz(y.commandDiffRad(y.mode=="budget")<=r.design.budget),1)
        end
    end
end
