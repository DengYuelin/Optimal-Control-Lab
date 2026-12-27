classdef TestExperiments < matlab.unittest.TestCase
    % Compare physics, rollout timing and measured cost to independent checks.
    properties (Access=private)
        cases
        design
    end
    methods (TestClassSetup)
        function setup(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            [t.cases,t.design] = lab.examples.double_integrator();
        end
    end
    methods (Test)
        function constantForceStep(t)
            obj = lab.systems.double_integrator(2,0.1);
            t.verifyEqual(obj.step([1;-0.5],4),[0.96;-0.3],AbsTol=1e-12)
        end

        function finiteCostMatchesValueFunction(t)
            c = t.cases(2);
            [r,s] = lab.compare(c.problem,c.policies,1);
            x0 = c.problem.x0;
            J = 0.5*x0'*t.design.Pshort(:,:,1)*x0;
            t.verifyEqual(r(2).J,J,AbsTol=1e-9)
            t.verifyLessThan(s.J(2),s.J(1))
            t.verifyLessThan(s.terminalError(2),s.terminalError(1))
            t.verifyGreaterThan(s.peakForce(2),s.peakForce(1))
        end

        function referenceAndEffort(t)
            c = t.cases(3);
            [r,s] = lab.compare(c.problem,c.policies,1);
            t.verifyEqual(r(2).X,c.problem.Xref,AbsTol=1e-12)
            t.verifyEqual(r(2).U,c.problem.Uref,AbsTol=1e-12)
            t.verifyEqual(r(2).X(:,41),[1;0],AbsTol=1e-12)
            t.verifyEqual(s.J(2),0,AbsTol=1e-12)
            t.verifyGreaterThan(s.J(1),0)
            % A unit push held over many samples still peaks at 1 N.
            t.verifyEqual(s.peakForce(2),1,AbsTol=1e-12)
            t.verifyEqual(s.rmsForce(2),sqrt(0.5),AbsTol=1e-12)
        end

        function constantPushRequiresIntegralActionForZeroOffset(t)
            c = t.cases(4);
            r = lab.compare(c.problem,c.policies,11);
            k = find(c.problem.bias,1);
            t.verifyEqual(r(2).U(k),0,AbsTol=1e-12)
            t.verifyEqual(r(2).applied(k),1,AbsTol=1e-12)
            t.verifyEqual(r(1).X(1,end),t.design.predictedOffset,AbsTol=1e-5)
            t.verifyLessThan(abs(r(2).X(1,end)),1e-4)
            t.verifyEqual(r(2).U(end),-1,AbsTol=1e-4)
            t.verifyEqual(diff(r(2).integral),c.problem.dt*r(2).X(1,1:end-1),AbsTol=1e-12)
        end

        function onlyTheObservationChanges(t)
            c = t.cases(6);
            state = rng;
            r = lab.compare(c.problem,c.policies,77);
            process = lab.compare(t.cases(5).problem,t.cases(5).policies,77);
            t.verifyEqual(rng,state)
            t.verifyEqual(r(1).X,process(2).X)
            t.verifyEqual(r(1).forceNoise,r(3).forceNoise)
            t.verifyEqual(r(2).sensorNoise,r(3).sensorNoise)
            t.verifyEqual(r(2).Xfbk,r(2).Z)
            t.verifyEqual(r(1).Xfbk,r(1).X)
            t.verifyGreaterThan(norm(r(2).X-r(3).X),1e-3)
            t.verifyEqual(r(3).U,-t.design.K*r(3).Xfbk(:,1:end-1),AbsTol=1e-12)
        end

        function noPreviewOfForceOrSensor(t)
            c = t.cases(6);
            d = lab.draw_noise(c.problem,12);
            [X,U] = lab.execute_policy(c.problem,c.policies(3),d);
            d.force(6) = d.force(6)+2;
            d.sensor(1,7) = d.sensor(1,7)+0.2;
            [Y,V] = lab.execute_policy(c.problem,c.policies(3),d);
            t.verifyEqual(Y(:,1:6),X(:,1:6))
            t.verifyEqual(V(:,1:6),U(:,1:6))
            t.verifyGreaterThan(abs(V(7)-U(7)),1e-4)
        end

        function handKalmanUpdate(t)
            % xhat^- = [2;1], Pi^- = diag([2 3]), innovation = [3;-4].
            [xhat,Pi,Ke] = lab.control.kalman_step([2;0],eye(2),1,[5;-3],...
                eye(2),[0;1],diag([1 2]),diag([1 1]));
            t.verifyEqual(Ke,diag([2/3 3/4]),AbsTol=1e-12)
            t.verifyEqual(xhat,[4;-2],AbsTol=1e-12)
            t.verifyEqual(Pi,Ke,AbsTol=1e-12)
        end

        function scalarAndTwoInputPlant(t)
            % A different plant callback and a vector command use the same runner.
            obj = struct('dt',1,'step',@(x,u) x+u);
            p = lab.problem_setup(obj,[3;4],2,eye(2),eye(2),2*eye(2));
            [r,s] = lab.compare(p,lab.feedback("Deadbeat",eye(2)),44);
            t.verifyEqual(r.U,[-3 0;-4 0])
            t.verifyEqual(s.peakForce,5)
            t.verifyEqual(s.J,25)
            t.verifyEqual(lab.getCost([zeros(2) [3;4]],zeros(2),p),25)
        end

        function validateHorizonAndWeights(t)
            p = t.cases(1).problem;
            t.verifyError(@() lab.getCost(p.Xref,p.Uref(:,2:end),p),'lab:Horizon')
            t.verifyError(@() lab.control.finite_lqr(1,1,1,0,1,2),'lab:Weight')
            t.verifyError(@() lab.execute_policy(p,lab.feedback("Bad",zeros(1,2,2))),'lab:Gain')
            t.verifyError(@() run_experiments([3 3],t.cases),'lab:Seeds')
        end

        function batchSummaryAndProcessExpectation(t)
            % The physical state stays exactly zero in the clean trial.
            % Independent force errors add a constant expected value per step.
            [s,r] = run_experiments(1:100,t.cases);
            process = s(s.policy=="LQR noisy",:);
            tolerance = 5*process.stdJ/sqrt(process.n);
            t.verifySize(s,[14 9])
            t.verifyEqual(height(r),9+5*100)
            t.verifyEqual(process.meanJ,t.design.expectedProcessCost,AbsTol=tolerance)
            t.verifyEqual(process.meanJ,s.meanJ(s.policy=="State LQR"))
            t.verifyLessThan(s.meanJ(s.policy=="LQG"),s.meanJ(s.policy=="Raw LQR"))
            t.verifyEqual(process.meanJ,mean(r.J(r.policy=="LQR noisy")),AbsTol=1e-12)
        end
    end
end
