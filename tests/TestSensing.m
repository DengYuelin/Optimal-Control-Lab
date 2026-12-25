classdef TestSensing < matlab.unittest.TestCase
    % Position sensing, causal estimates and a deliberately unobservable bias.
    properties (Access=private)
        cases
        design
    end
    methods (TestClassSetup)
        function setup(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            [t.cases,t.design] = lab.examples.partial_sensing();
        end
    end
    methods (Test)
        function scalarMeasurementCorrectsVelocity(t)
            % Predicted mean is zero, prior cross covariance is 2.
            [x,Pi,Ke] = lab.control.kalman_step(zeros(2,1),[4 2;2 3],0,0.5,...
                eye(2),[0;1],zeros(2),1,[1 0]);
            t.verifyEqual(Ke,[0.8;0.4],AbsTol=1e-12)
            t.verifyEqual(x,[0.4;0.2],AbsTol=1e-12)
            t.verifyEqual(Pi,[0.8 0.4;0.4 2.2],AbsTol=1e-12)
        end

        function differenceEstimatesIntervalAverage(t)
            c = t.cases(1);
            d = lab.draw_noise(c.problem,9);
            d.sensor(:) = 0;
            d.force(:) = 0;
            d.force(1) = 2;
            [X,~,s] = lab.execute_policy(c.problem,c.policies(2),d);
            t.verifyEqual(X(:,2),[0.0025;0.1],AbsTol=1e-12)
            t.verifyEqual(s.Xfbk(:,2),[0.0025;0.05],AbsTol=1e-12)
            t.verifyEqual(s.Xfbk(2,2:end),diff(s.Z)/c.problem.dt,AbsTol=1e-12)
        end

        function matchedNoiseAndNoPreview(t)
            c = t.cases(1);
            runs = lab.compare(c.problem,c.policies,18);
            t.verifySize(runs(3).Z,[1 numel(c.problem.tseq)])
            t.verifyEqual(runs(2).forceNoise,runs(3).forceNoise)
            t.verifyEqual(runs(2).sensorNoise,runs(3).sensorNoise)
            d = lab.draw_noise(c.problem,18);
            d.sensor(8) = d.sensor(8)+0.2;
            for i = 2:3
                [~,U] = lab.execute_policy(c.problem,c.policies(i),d);
                t.verifyEqual(U(1:7),runs(i).U(1:7))
                t.verifyGreaterThan(abs(U(8)-runs(i).U(8)),1e-6)
            end
            % A scalar reading is not a two-component raw state.
            raw = lab.feedback("Raw",t.design.K,struct('source',"raw"));
            t.verifyError(@() lab.execute_policy(c.problem,raw,d),'lab:Observation')
        end

        function biasAndPositionAreIndistinguishable(t)
            t.verifyEqual(rank(t.design.O),2)
            t.verifyEqual(rank(t.design.Oa),2)
            t.verifyEqual(t.design.Oa*[1;0;-1],zeros(3,1),AbsTol=1e-12)
            a = lab.compare(t.cases(2).problem,t.cases(2).policies,2);
            b = lab.compare(t.cases(3).problem,t.cases(3).policies,2);
            t.verifyEqual(a.Xfbk(:,1),[0.15;0],AbsTol=1e-12)
            t.verifyEqual(a.Z,b.Z,AbsTol=1e-12)
            t.verifyEqual(a.Xfbk,b.Xfbk,AbsTol=1e-12)
            t.verifyEqual(a.U,b.U,AbsTol=1e-12)
            dx = b.X-a.X;
            t.verifyEqual(dx,repmat([0.15;0],1,size(dx,2)),AbsTol=1e-12)
        end

        function batchAndInteractiveExample(t)
            [summary,trials] = run_experiments(1:10,t.cases);
            t.verifyEqual(height(trials),50)
            t.verifyLessThan(summary.meanJ(3),summary.meanJ(2))
            [r,fig] = chapter02('off');
            t.addTeardown(@delete,fig)
            t.verifyEqual(string(fig.Visible),"off")
            t.verifyNumElements(findall(fig,'Type','axes'),4)
            v = r(1).scores.velocityEstimateRMSE;
            t.verifyEqual(v(1),0)
            t.verifyLessThan(v(3),v(2))
        end
    end
end
