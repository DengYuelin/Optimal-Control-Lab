classdef TestChapter1Pendulum < matlab.unittest.TestCase
    % Exercise the numbered lessons and verify the physical comparisons.
    properties (Access=private)
        book
        folder
    end

    methods (TestClassSetup)
        function runLessons(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            tmp = t.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            t.folder = tmp.Folder;
            t.book = run_lab(["1.4" "1.5" "1.6" "1.7"],t.folder);
        end
    end

    methods (Test)
        function exportByLessonNumber(t)
            files = ["chapter1_04.png" "chapter1_05.png" "chapter1_06.png" "chapter1_07.png"];
            t.verifyTrue(all(isfile(fullfile(t.folder,files))))
            t.verifyTrue(all(cellfun(@isempty,t.book(1:3))))
        end

        function nonlinearReferenceConservesEnergy(t)
            r = t.book{4};
            E = 0.5*r.reference(2,:).^2 + 9.81*(1-cos(r.reference(1,:)));
            t.verifyEqual(r.reference(:,1),[1;0],AbsTol=1e-12)
            t.verifyEqual(E,r.energy(1,1)*ones(size(E)),AbsTol=1e-11)
            t.verifyGreaterThan(r.period,2*pi/sqrt(9.81))
            t.verifyEqual(diff(r.crossingTime),r.period*ones(1,numel(r.crossingTime)-1),AbsTol=1e-12)
        end

        function sampleOrderAndImplicitResidual(t)
            r = t.book{4};
            obj = lab.systems.pendulum();
            t.verifyEqual(r.X(1,2,1),1,AbsTol=1e-12)
            t.verifyEqual(r.X(:,2,2),obj.step([1;0],0),AbsTol=1e-12)
            x = r.X(:,:,4);
            mid = (x(:,2:end)+x(:,1:end-1))/2;
            t.verifyEqual(diff(x,1,2),r.dt*[mid(2,:);-9.81*sin(mid(1,:))],AbsTol=1e-12)
        end

        function rotationAndPhaseAreSeparate(t)
            r = t.book{4};
            s = r.summary;
            t.verifyLessThan(s.barrierTime(1),s.firstRotation(1))
            t.verifyTrue(all(isnan(s.firstRotation(2:end))))
            t.verifyTrue(isnan(r.phaseLag(1,end)))
            t.verifyLessThan(r.phaseLag(2,end),0)
            t.verifyGreaterThan(r.phaseLag(4,end),0)
            t.verifyLessThan(abs(s.periodError(3)),1e-5)
            t.verifyLessThan(r.fine.summary.peakRelativeError,s.peakRelativeError)
        end

        function clippingChangesTheNextState(t)
            r = t.book{5};
            x = r.limited(2);
            i = find(abs(x.U)>x.cap,1);
            p = r.tracking.problem;
            t.assertNotEmpty(i)
            t.verifyEqual(r.limited(1).X,r.tracking.runs(3).X,AbsTol=1e-12)
            t.verifyEqual(max(abs(x.applied)),x.cap,AbsTol=1e-12)
            t.verifyEqual(x.X(:,i+1),p.step(x.X(:,i),x.applied(i)),AbsTol=1e-12)
            t.verifyGreaterThan(norm(x.X(:,i+1)-p.step(x.X(:,i),x.U(i))),1e-6)
            t.verifyLessThan(r.summary.endAngleError(2),1e-3)
            t.verifyGreaterThan(r.summary.endAngleError(3),1)
        end

        function noOffsetNeedsNoCorrection(t)
            [r,f] = chapter1_05('off',0);
            t.addTeardown(@delete,f)
            t.verifyEqual(r.tracking.runs(3).X,r.tracking.problem.Xref,AbsTol=1e-8)
            t.verifyLessThan(r.tracking.scores.correctionRMS(3),1e-8)
            t.verifyGreaterThan(r.summary.clippedSteps(2),0)
        end

        function twoWaysToDifferentiateTheStep(t)
            r = t.book{6};
            t.verifyEqual(r.auto,r.manual,AbsTol=1e-13)
            t.verifyEqual(r.manual(:,3,1),[0.05^2;0.05],AbsTol=1e-14)
            t.verifyGreaterThan(max(abs(diff(r.auto(2,1,:)))),1e-4)
        end

        function adjointIncludesTerminalAndFutureCost(t)
            r = t.book{6};
            p = r.problem;
            t.verifyEqual(r.lambda(:,end),p.Qf*(r.X(:,end)-p.Xref(:,end)),AbsTol=1e-12)
            t.verifyEqual(r.direct(1),0,AbsTol=1e-12)
            t.verifyLessThan(r.future(1),-1)
            t.verifyEqual(r.gradient,r.central,AbsTol=1e-6)
            t.verifyLessThan(r.sweep.maxError(4),min(r.sweep.maxError([1 end])))
            t.verifyEqual(r.kick.predicted,r.gradient(1)*r.kick.delta,AbsTol=1e-12)
            t.verifyGreaterThan(r.kick.endAngleChange(end),0)
        end

        function gradientAndSolverShareObjective(t)
            g = t.book{6};
            r = t.book{7};
            t.verifyEqual(g.problem.Xref,r.problem.Xref,AbsTol=1e-12)
            t.verifyEqual(lab.getCost(g.X,g.U,r.problem),g.J,AbsTol=1e-9)
            t.verifyEqual(r.first.commandGap,0,AbsTol=1e-12)
            t.verifyGreaterThan(r.first.nextDirectionGap,0.1)
            t.verifyEqual(r.iLQR.J,r.DDP.J,AbsTol=1e-6)
        end

        function acceptedTrialMatchesOptimization(t)
            r = t.book{7};
            row = r.search.alpha==r.acceptedAlpha;
            t.verifyEqual(r.search.J(1),r.base.J,AbsTol=1e-9)
            t.verifyEqual(r.search.J(row),r.DDP.info.cost(r.update+1),AbsTol=1e-9)
            t.verifyLessThan(r.search.J(row),r.base.J)
            t.verifyGreaterThan(r.search.J(end),r.base.J)
            t.verifyGreaterThan(r.search.noFeedback(row),r.base.J)
        end

        function replayUsesRecordedAngles(t)
            r = t.book{5};
            fig = lab.examples.replay_pendulum(r,'off');
            t.addTeardown(@delete,fig)
            slider = findobj(fig,'Tag','frame');
            slider.Value = 21;
            slider.Callback(slider,[])
            bob = findobj(fig,'Tag','bob3');
            angle = r.limited(2).X(1,21);
            t.verifyEqual([bob.XData;bob.YData],[sin(angle);-cos(angle)],AbsTol=1e-12)
            t.verifyEqual(string(fig.Visible),"off")
        end
    end
end
