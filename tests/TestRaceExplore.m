classdef TestRaceExplore < matlab.unittest.TestCase
    % Check the blind driving interface, controls and map-frame handoff.
    methods (TestClassSetup)
        function courseRoot(test)
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))))
        end
    end
    methods (Test)
        function stoppingDistance(test)
            clearScan = 8*ones(216,1);
            [cmd,info] = lab.racing.explore_step(clearScan,2,0);
            test.verifyEqual(cmd(5)^2/4+.2*cmd(5)+.35,cmd(4),'AbsTol',1e-12)
            test.verifyEqual(cmd(6),2.6)
            test.verifyEqual(cmd(3),info.angle(info.id))
            blocked = lab.racing.explore_step(.15*ones(216,1),2,0);
            test.verifyEqual(blocked(6),0)
            test.verifyEqual(blocked(2),-4)
        end

        function controlChronology(test)
            [z,scan,truth] = lab.racing.explore_log();
            test.verifySize(scan.range,[1701 216])
            test.verifyEqual(z.t,truth.t)
            test.verifyEqual(scan.t,z.t(1:4:end))
            test.verifyTrue(isnan(z.deltaApplied(end)))
            test.verifyEqual(.030876*z.omegaRear,truth.vx,'AbsTol',1e-8)
            test.verifyEqual(lab.racing.explore_step(scan.range(1,:)',0,0),...
                [-.012 3 -.02 3.6 sqrt(.16+13)-.4 2.6],'AbsTol',1e-8)
        end

        function firstLapAndReplay(test)
            r = chapter3_11(false);
            test.verifyLessThan(max(r.replayMax),1e-8)
            test.verifyEqual(r.runs.explore.t(r.first),4.04,'AbsTol',1e-10)
            test.verifyEqual(r.summary.lapS([1 4 5]),[67.04;46.12;47],'AbsTol',1e-10)
            test.verifyTrue(all(isnan(r.summary.lapS([2 3]))))
            test.verifyFalse(any(r.summary.contact))
            test.verifyEqual(r.summary.negativeTicks(4:5),[291;20])
            test.verifyGreaterThan(r.summary.bendMinM(5),0)
            test.verifyLessThan(r.summary.bendMinM(4),0)
        end

        function frameRoundTrip(test)
            x = [0 0 0;2 1 pi];
            left = [1 2 0]; right = [2 3 pi/2];
            y = lab.racing.frame_change(x,left,right);
            test.verifyEqual(y,[4 2 pi/2;3 4 3*pi/2],'AbsTol',1e-12)
            test.verifyEqual(lab.racing.frame_change(y,right,left),x,'AbsTol',1e-12)
            r = lab.racing.handoff_trial([1.94 1 pi],[1.86 1 pi],[1.9 1.4 -pi+.1],2,.09,.1);
            test.verifyEqual(r.cmd(:,3),r.cmd(:,1),'AbsTol',1e-10)
            test.verifyEqual(r.X(:,:,3),r.X(:,:,1),'AbsTol',1e-10)
        end

        function correctionAndFallback(test)
            r = chapter3_14(false);
            test.verifyTrue(r.verified)
            test.verifyEqual(r.mode,"mapAligned")
            test.verifyEqual(r.t,47,'AbsTol',1e-8)
            test.verifyEqual(r.trial.cmd(1,2),.434,'AbsTol',1e-9)
            test.verifyLessThan(r.referenceError,1e-10)
            test.verifyGreaterThan(r.summary.peakCm(2),35)
            early = chapter3_14(false,'',r.t-.04);
            test.verifyFalse(early.verified)
            test.verifyEqual(early.mode,"explore")
            test.verifyEqual(early.before,early.after)
            test.verifyEqual(early.trial.cmd(:,2),early.trial.cmd(:,1),'AbsTol',1e-10)
            test.verifyLessThanOrEqual(early.local(6),2.6)
        end
    end
end
