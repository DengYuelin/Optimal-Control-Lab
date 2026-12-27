classdef TestNotation < matlab.unittest.TestCase
    % Verify conventions at the boundaries between lessons and languages.
    methods (TestClassSetup)
        function useCourseRoot(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root))
        end
    end

    methods (Test)
        function signedFeedbackAndLineSearch(t)
            % The same +0.1 m deviation should give the same correction.
            p = struct('x0',0.1,'step',@(x,u) x+u);
            [~,u] = lab.control.trajectory_step(p,[0 0],0,0,-2,1);
            schedule = [0 0 0 2 0 0; 1 0 0 2 0 0];
            steering = lab.racing.track_step(schedule,0,0.1,0,0,struct('steer',[-1 1]));
            t.verifyEqual([u steering],[-0.2 -0.2],AbsTol=1e-14)
            % alpha scales the new feedforward increment only.
            [~,trial] = lab.control.trajectory_step(p,[0 0],0,0.3,-2,0.5);
            t.verifyEqual(trial,-0.05,AbsTol=1e-14)
        end

        function squareReferenceKeepsStateOrder(t)
            % Four state variables, four samples. Shape alone hides a transpose.
            p.Xref = [0.01:0.01:0.04; pi*ones(1,4); zeros(2,4)];
            p.Uref = zeros(1,3);
            p.maxiter = 0;
            plan = lab.cartpole.design_policy("iLQR",p);
            t.verifyEqual(plan.X(:,1),p.Xref(:,1))
            t.verifySize(plan.U,[1 3])
            t.verifySize(plan.K,[1 4 3])
        end

        function signedAndSubtractedQuadGainsMatch(t)
            r = lab.quad.tracking();
            t.verifyGreaterThan(norm(r.L(:)),0)
            t.verifyEqual(r.Kilqr,-r.L)
            t.verifySize(r.Kilqr,[4 12 size(r.ref.X,2)-1])
        end

        function physicsRowAndControlTick(t)
            p = lab.racing.scenario();
            a = lab.racing.rollout(p,p.speeds(1));
            tick = 82;
            k = tick+1;
            j = a.sample(k);
            t.verifyEqual(j,329)
            t.verifyEqual([a.t(j) a.samples.t_s(k) tick*p.Ts],[3.28 3.28 3.28],AbsTol=1e-12)
            t.verifyEqual(a.U(j,:),a.samples{k,{'delta_rad','a_mps2'}})
            t.verifyEqual(size(a.X,1),size(a.U,1)+1)
        end

        function replotUsesExperimentAndDisplaysLesson(t)
            [r,f] = chapter2_07('off');
            t.addTeardown(@delete,f)
            t.verifyEqual([r.experiment r.lesson],[6 7])
            t.verifyEqual(r.pair.lesson,"2.7")
            t.verifyEqual(size(r.local.x,1),size(r.local.u,1)+1)
            redraw = lab.racing.plot_benchmark(r,'off');
            t.addTeardown(@delete,redraw)
            t.verifyTrue(startsWith(redraw.Name,'2.7 '))
            legacy = rmfield(r,'experiment');
            legacy.lesson = 6;
            restored = lab.racing.plot_benchmark(legacy,'off');
            t.addTeardown(@delete,restored)
            t.verifyEqual(restored.Name,redraw.Name)
        end

        function sharedLessonHasDistinctExperiments(t)
            t.verifyEqual(lab.racing.experiment_lesson([9 10 13 14]),[13 13 16 16])
        end

        function gpResidualUnitsAndLegacyNames(t)
            [r,f] = chapter2_15('off');
            t.addTeardown(@delete,f)
            t.verifyEqual(r.oneStep.Properties.VariableNames,{'headingErrorRateRadPerS','accelMps2'})
            t.verifyEqual(r.oneStep{'GP',:},r.quality{'GP',{'yawRate','accel'}})
        end
    end
end
