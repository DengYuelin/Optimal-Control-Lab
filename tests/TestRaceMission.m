classdef TestRaceMission < matlab.unittest.TestCase
    properties
        runData
    end
    methods (TestClassSetup)
        function replay(test)
            root = fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(root))
            test.runData = chapter3_26(false);
        end
    end
    methods (Test)
        function noMapBeforeClosure(test)
            r = test.runData;
            scan = r.prefix;
            scan.range = scan.range(1:8,:);
            scan.t = scan.t(1:8);
            [road,g] = lab.racing.mission_map(r.z(1:29,:),scan);
            test.verifyEmpty(road)
            test.verifyFalse(g.verified)
            test.verifyTrue(r.graph.verified)
            test.verifyEqual(r.prefix.t(end),r.switchS)
            test.verifyEqual(r.graph.frame,numel(r.prefix.t))
            test.verifyGreaterThanOrEqual(r.graph.evidence.streak(end),3)
            test.verifyGreaterThan(r.switchS,r.t(r.gate(2)))
            fallback = lab.racing.mission_map(r.z,r.prefix,"bundled");
            test.verifyEqual(r.road.skeleton,fallback.skeleton)
            test.verifyEqual(r.road.rows,fallback.rows,'AbsTol',1e-10)
        end

        function continuousClockAndQueue(test)
            r = test.runData;
            a = r.ticks;
            test.verifyEqual(r.lesson,26)
            test.verifyLessThan(r.replayMax,1e-6)
            test.verifyEqual(a.t,r.t(1:4:end-1),'AbsTol',1e-10)
            test.verifyEqual(a.action=="explore",a.t<r.switchS)
            k = find(a.action=="base",1);
            test.verifyEqual(a.appliedAcc(k:k+1),zeros(2,1))
            test.verifyEqual(a.appliedAcc(k+2:end),a.acc(k:end-2))
            test.verifyEqual(a.action=="base",a.progress<r.road.L)
            test.verifyLessThanOrEqual(max(a.target(k:end)),2.4)
            test.verifyGreaterThan(min(a.v(k:end)),0)
        end

        function judgeAndTraffic(test)
            r = test.runData;
            test.verifyEqual(r.status,"finished")
            test.verifyEqual(r.valid,6)
            test.verifyEqual(r.finishRate,1)
            test.verifyEqual(r.summary.lapS,diff(r.t(r.gate)))
            test.verifyEqual(r.summary.contact,zeros(6,1))
            test.verifyGreaterThan(min(r.summary.wallM),0)
            test.verifyEqual(find(isfinite(r.summary.gapM)),[4;5])
            test.verifyGreaterThan(min(r.summary.gapM(4:5)),.40)
            test.verifyLessThan(r.summary.lapS(3),r.summary.lapS(2))
            test.verifyTrue(isnan(r.summary.locCm(1)))
            test.verifyLessThan(max(r.summary.locCm(2:6)),10)
            test.verifyEqual(nnz(r.changes.action=="pass"),2)
            test.verifyEqual(nnz(r.changes.action=="clear"),2)
            a = r.ticks;
            first = find(isfinite(a.passGap) & a.action=="pass" & [true;a.action(1:end-1)~="pass"]);
            test.verifyNumElements(first,2)
            test.verifyGreaterThan(min(a.passGap(first)),0)
            test.verifyLessThan(a.returnAt(first(1)),a.returnAt(first(2)))
            test.verifyEqual(nnz(diff(a.merge==1)==1),2)
        end

        function rejectedScansAndRecovery(test)
            a = test.runData.ticks;
            k = find(a.missing);
            test.verifyNumElements(k,8)
            test.verifyEqual(diff(k),ones(7,1))
            test.verifyEqual(a.accepted(k),zeros(8,1))
            test.verifyEqual(find(a.action=="recover"),(k(1)+1:k(end)+2)')
            test.verifyEqual(a.target(a.action=="recover"),.9*ones(9,1))
            test.verifyEqual(a.action(k(end)+3),"race")
            test.verifyEqual(a.accepted(k(end)+(1:3)),ones(3,1))
        end

        function retainFailedRun(test)
            r = chapter3_26(false,"sparse");
            test.verifyLessThan(r.replayMax,1e-6)
            test.verifyEqual(r.summary.lapS(1:3),test.runData.summary.lapS(1:3))
            test.verifyEqual(r.valid,3)
            test.verifyEqual(r.finishRate,.75)
            test.verifyEqual(r.status,"reverse")
            test.verifyTrue(isnan(r.summary.lapS(4)))
            test.verifyLessThan(r.truth(end,4),0)
            k = find(r.ticks.action=="follow",1);
            test.assertNotEmpty(k)
            test.verifyLessThan(r.ticks.passGap(k),0)
            test.verifyGreaterThan(r.ticks.exitGap(k),0)
            test.verifyFalse(any(r.ticks.action=="pass"))
        end
    end
end
