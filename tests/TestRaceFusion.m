classdef TestRaceFusion < matlab.unittest.TestCase
    % Replay causality and calibration checks for lessons 3.5 and 3.6.
    properties (Access = private)
        calibration
        asynchronous
    end
    methods (TestClassSetup)
        function runLessons(test)
            root = fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(root))
            test.calibration = chapter3_05(false);
            test.asynchronous = chapter3_06(false);
        end
    end
    methods (Test)
        function predictionMatchesStraightMotion(test)
            p = test.calibration.packet;
            p.fix = p.fix([],:);
            p.speed(:) = 2;
            p.gyro(:) = 0;
            out = lab.racing.fusion_ekf(p);
            test.verifyEqual(out.x,[2*p.t zeros(numel(p.t),5)],'AbsTol',1e-11)
            test.verifyGreaterThanOrEqual(min(eig(out.finalCov)),-1e-12)
        end

        function calibrationNeedsExcitation(test)
            r = test.calibration;
            test.verifyEqual(r.probes.angularRank,[1;1;2])
            test.verifyGreaterThan(r.probes.gyroStdPct(1),4.9)
            test.verifyLessThan(r.probes.gyroStdPct(3),.3)
            test.verifyEqual(r.fixed.x(:,4:6),zeros(numel(r.t),3))
            test.verifyEqual(r.joint.x(end,4:6),r.ref.cal,'AbsTol',.005)
            test.verifyEqual(r.summary.rmsPositionCm,[98.298;2.894;2.370],'AbsTol',.005)
            test.verifySize(r.ref.control,[435 1])
        end

        function angleWrapDoesNotChangeDecision(test)
            r = test.calibration;
            p = r.packet;
            p.fix.pose(:,3) = p.fix.pose(:,3)+2*pi;
            out = lab.racing.fusion_ekf(p);
            test.verifyEqual(out.x,r.joint.x,'AbsTol',1e-11)
            test.verifyLessThan(max(abs(out.innovation(:,3))),.1)
        end

        function latePacketCannotChangePastOutputs(test)
            r = test.asynchronous;
            p = r.delayed;
            p.fix.pose(2,1) = p.fix.pose(2,1)+.05;
            j = p.fix.arrival(2); % sampled 0.20, arrived 0.38 after 0.30 fix
            altered = lab.racing.fusion_ekf(p);
            test.verifyEqual(altered.x(1:j-1,:),r.aligned.x(1:j-1,:))
            test.verifyGreaterThan(norm(altered.x(j,:)-r.aligned.x(j,:)),0)
            test.verifyEqual(altered.extraSteps(j),18)
        end

        function replayRetainsNewerUpdates(test)
            r = test.asynchronous;
            % At 0.38 s both runs know exactly the first three fixes.
            j = r.delayed.fix.arrival(2);
            test.verifyEqual(r.aligned.x(j,:),r.instant.x(j,:),'AbsTol',1e-12)
            test.verifyEqual(r.aligned.sigma(j,:),r.instant.sigma(j,:),'AbsTol',1e-12)
            test.verifyEqual(nnz(r.timeline.overtaken),29)
            test.verifyFalse(r.timeline.received(end))
            test.verifyTrue(isnan(r.timeline.nis(end)))
            test.verifyEqual(r.commands.deliveryTime(431),17.24,'AbsTol',1e-9)
            test.verifyEqual(r.timeline.arrivalS(172),17.28,'AbsTol',1e-9)
        end

        function gatingMatchesRemovingThreeSpikes(test)
            r = test.asynchronous;
            p = r.corrupted;
            p.fix(r.timeline.spike,:) = [];
            without = lab.racing.fusion_ekf(p);
            test.verifyEqual(r.gated.received & ~r.gated.accepted,r.timeline.spike)
            test.verifyEqual(r.gated.x,without.x,'AbsTol',1e-11)
            test.verifyEqual(r.cleanGate.x,r.aligned.x)
            test.verifyEqual(r.summary.rmsPositionCm([2 3 5 6]),[20.561;3.959;9.188;4.056],'AbsTol',.005)
        end

        function rejectFixBeforeMeasurement(test)
            p = test.asynchronous.delayed;
            p.fix.arrival(2) = p.fix.stamp(2)-1;
            test.verifyError(@() lab.racing.fusion_ekf(p),'lab:FixTime')
        end
    end
end
