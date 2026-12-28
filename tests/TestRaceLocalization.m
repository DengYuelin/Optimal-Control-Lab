classdef TestRaceLocalization < matlab.unittest.TestCase
    % Global search, failure monitor and actual 2.6 tracker observations.
    methods (TestClassSetup)
        function courseRoot(test)
            root = fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(root))
        end
    end
    methods (Test)
        function distanceFieldAndSensorOrigin(test)
            f = struct('cell',.05,'origin',[0 0],'arm',.2,'cap',.30,...
                'distance',repmat([.10 .05 0 .05 .10 .15 .20 .25],8,1));
            x = [-.175 .025 0;-.125 .025 0;1 1 0];
            cost = lab.racing.scan_cost(f,x,0,.10);
            test.verifyEqual(cost,[0;.05^2;.30^2],'AbsTol',1e-14)
            test.verifyError(@() lab.racing.scan_cost(f,x,0,-1),'lab:Scan')
        end

        function fullClockAndBlindInitialization(test)
            [z,~,s] = lab.racing.lidar_log();
            test.verifySize(s.range,[436 108])
            test.verifyEqual(s.t,z.t(1:4:end))
            f = lab.racing.likelihood_field();
            [cloud,x,info] = lab.racing.particle_step(f,[],[],s.angle,s.range(1,:),...
                RandStream('mt19937ar','Seed',3901));
            test.verifySize(cloud,[2048 3])
            test.verifyGreaterThanOrEqual(info.ess,1)
            test.verifyLessThanOrEqual(info.ess,2048)
            test.verifyLessThanOrEqual(info.mass,1+1e-12)
            test.verifyLessThan(sqrt(lab.racing.scan_cost(f,x,s.angle,s.range(1,:))),.14)
            [again,y] = lab.racing.particle_step(f,[],[],s.angle,s.range(1,:),...
                RandStream('mt19937ar','Seed',3901));
            test.verifyEqual(again,cloud)
            test.verifyEqual(x,y)
        end

        function localMinimaAndReset(test)
            trial = run_lab("3.9",test.applyFixture(...
                matlab.unittest.fixtures.TemporaryFolderFixture).Folder);
            r = trial{9};
            test.verifyEqual(r.summary.found,[6;0;6;6])
            test.verifyEqual(r.summary.wrongLocks,[0;5;0;2])
            test.verifyEqual(r.alarmS,[.08;.08;.08;.72;.08;.48],'AbsTol',1e-8)
            a = r.trials(4);
            before = r.time<a.alarm;
            test.verifyEqual(a.pose(before,:,4),a.pose(before,:,2))
            test.verifyTrue(all(isnan(a.mass(before,2))))
            test.verifyGreaterThan(a.errorM(1,2),2)
            test.verifyLessThan(a.errorM(end,4),.1)
            % Both EKFs see the same published fixes. An overconfident bad
            % initial pose makes even the correct global fixes fail the gate.
            test.verifyEqual(r.filterSummary.received,[145;145;238;238])
            test.verifyEqual(r.filterSummary.accepted,[145;0;238;0])
            test.verifyEqual(r.filterSummary.found,[0;0;3;0])
            test.verifyEqual(a.filter.pose(:,:,2),a.filter.pose(:,:,4))
            test.verifyTrue(all(isnan(a.filter.nis(~a.filter.received))))
            test.verifyError(@() run_lab("3.27"),'lab:Chapters')
        end

        function independentClosedLoops(test)
            [summary,runs] = lab.racing.localization_runs();
            test.verifyEqual(summary.status,repmat("finished",4,1))
            test.verifyEqual(summary.ticks,[226;222;227;226])
            test.verifyEqual(summary.scans,[0;0;46;226])
            test.verifyEqual(summary.trueCm,[2.2219;13.933;3.5646;2.6973],'AbsTol',.001)
            test.verifyLessThan(max(summary.maxDiff),1e-6)
            test.verifyGreaterThan(summary.commandDiffRad(3),summary.commandDiffRad(4))
            test.verifyTrue(all(isnan(runs.pf25{end,9:20})))
        end
    end
end
