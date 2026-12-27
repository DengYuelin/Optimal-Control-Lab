classdef TestChapter1Cartpole < matlab.unittest.TestCase
    % Cross-lesson checks for the numbered cart-pole experiments.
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
            before = rng;
            t.book = run_lab("1."+string(8:12),t.folder);
            t.assertEqual(rng,before)
        end
    end

    methods (Test)
        function numberedExports(t)
            files = compose("chapter1_%02d.png",8:12);
            t.verifyTrue(all(isfile(fullfile(t.folder,files))))
            t.verifyTrue(all(cellfun(@isempty,t.book(1:7))))
            t.verifyError(@() run_lab("1.08"),'lab:Chapters')
            t.verifyError(@() run_lab(["1.10" "1.10"]),'lab:Chapters')
        end

        function originalReferenceFeedsIdentification(t)
            swing = t.book{8}.runs(1,1);
            id = t.book{9};
            t.verifyEqual(swing.X,id.Xref,AbsTol=1e-12)
            t.verifyEqual(swing.U,id.resolution.U,AbsTol=1e-12)
            t.verifyEqual(swing.U(1),0.1,AbsTol=1e-12)
            t.verifyEqual(swing.X(:,2),[0;0;0.005;-0.005],AbsTol=1e-12)
            t.verifyEqual(nnz(diff(swing.isLQR)),1)
        end

        function speedGateOnlyChangesTheFastDecision(t)
            r = t.book{8};
            s = r.runs(2,:);
            f = r.runs(3,:);
            t.verifyEqual(s(1).X(1:3,1),f(1).X(1:3,1),AbsTol=1e-12)
            t.verifyEqual(s(1).U,s(2).U,AbsTol=1e-12)
            t.verifyTrue(f(1).isLQR(1))
            t.verifyFalse(f(2).isLQR(1))
            k = find(f(2).isLQR,1);
            t.assertNotEmpty(k)
            t.verifyLessThan(abs(f(2).X(4,k)),r.speedLimit)
            t.verifyTrue(all(f(2).isLQR(k:end)))
            t.verifyTrue(all([f.settled]))
            t.verifyGreaterThan(max(abs(f(1).X(1,:))),r.travelLimit)
            t.verifyLessThan(max(abs(f(2).X(1,:))),r.travelLimit)
        end

        function distinguishLengthFromIntegration(t)
            r = t.book{9};
            d = r.resolution;
            s = d.summary;
            t.verifyEqual(s.substeps.*s.stepSeconds,0.05*ones(4,1),AbsTol=1e-12)
            t.verifyTrue(all(diff(s.knownOmegaRMSE)<0))
            t.verifyGreaterThan(min(s.nominalOmegaRMSE),1e3*max(s.knownOmegaRMSE))
            t.verifyEqual(r.lhat,d.trueLength,AbsTol=1e-7)
            t.verifyEqual(d.lhat,d.trueLength,AbsTol=1e-4)
            t.verifyEqual(r.runs(2).J,r.runs(3).J,AbsTol=1e-5)
        end

        function pairedMotorTrialsAndEstimatorFactorial(t)
            r = t.book{10};
            t.verifyLessThan(r.additiveGainError,1e-10)
            t.verifyEqual(r.summary.meanJ(1),r.summary.meanJ(2),AbsTol=1e-7)
            t.verifyEqual(r.matchedTrials.seed,r.trials.seed(1:40),AbsTol=1e-12)
            t.verifyEqual(r.matchedDelta,r.matchedTrials.J(21:40)-r.matchedTrials.J(1:20),AbsTol=1e-10)
            t.verifyEqual(r.sensors.policy,repmat(["iLQR";"iLQG";"iLQR + EKF";"iLQG + EKF"],2,1))
            t.verifyEqual(r.sensorTrials.seed,repmat((9001:9020)',8,1),AbsTol=1e-12)
            t.verifyEqual(r.sensors.failed,sum(~reshape(r.sensorTrials.finite,20,[]),1)',AbsTol=1e-12)
            t.verifyTrue(all(isnan(r.sensors.meanJ(r.sensors.failed>0))))
            t.verifyEqual(r.raw.Z-r.raw.X,r.filtered.Z-r.filtered.X,AbsTol=1e-10)
        end

        function meanAndVarianceAreDifferentInterventions(t)
            r = t.book{11};
            t.verifyEqual(r.plant.l,r.model.l,AbsTol=1e-12)
            t.verifyNotEqual(r.plant.mc,r.model.mc)
            S = [r.training.X(:,1:end-1);r.training.U];
            t.verifyEqual(r.GP.inputs,S(:,r.trainIndices),AbsTol=1e-12)
            t.verifyFalse(any(ismember(r.trials.seed,[748 749])))
            t.verifyEqual(r.trials.seed,repmat((9001:9020)',4,1),AbsTol=1e-12)
            J = reshape(r.trials.J,20,4);
            t.verifyEqual(r.paired,J(:,[2 4 3 4])-J(:,[1 3 1 2]),AbsTol=1e-10)
            t.verifyGreaterThan(norm(r.plans(1).U-r.plans(3).U),1e-6)
            t.verifyGreaterThan(norm(r.plans(2).U-r.plans(4).U),1e-6)
            t.verifyLessThan(r.validation.gpRMSE(3),r.validation.nominalRMSE(3))
            t.verifyGreaterThan(r.probe.sigma(end),r.probe.sigma(61))
        end

        function gpMeanEntersTheStateTransitionOnce(t)
            r = t.book{11};
            k = 32;
            a = r.plans(3);
            b = r.plans(4);
            step = @(x,u) lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,x,u,r.model,0.05);
            t.verifyEqual(a.X(:,k+1),step(a.X(:,k),a.U(k)),AbsTol=1e-10)
            mu = lab.cartpole.predict_GP(r.GP,[b.X(:,k);b.U(k)]);
            t.verifyEqual(b.X(:,k+1),step(b.X(:,k),b.U(k))+mu,AbsTol=1e-10)
        end

        function mpcSeesThePushOnlyAfterExecution(t)
            r = t.book{12};
            m = r.runs(3,1);
            k = find(r.push,1);
            t.verifyEqual(nnz(r.push),4)
            t.verifyEqual(m.U,cellfun(@(q) q.U(1),m.predictions),AbsTol=1e-12)
            t.verifyEqual(m.predictions{k+1}.X(:,1),m.X(:,k+1),AbsTol=1e-12)
            t.verifyGreaterThan(abs(m.U(k+1)-m.predictions{k}.U(2)),1)
            t.verifyEqual(r.runs(2,2).U(1),r.runs(1,2).U(1),AbsTol=1e-12)
            t.verifyEqual(r.summary.J,[r.runs.J]',AbsTol=1e-9)
            t.verifyLessThan(r.gainError,1e-8)
        end

        function replayKeepsRecordedForceAndDisturbance(t)
            r = t.book{12};
            t.verifyEqual(r.replay.push,r.push,AbsTol=1e-12)
            t.verifyEqual(r.replay.trace.U,r.runs(3,1).U,AbsTol=1e-12)
            f = lab.cartpole.replay(r,struct('visible','off','time',2.05));
            t.addTeardown(@delete,f)
            t.verifyEqual(string(f.Visible),"off")
        end
    end
end
