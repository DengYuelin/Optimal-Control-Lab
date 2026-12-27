classdef TestRaceSolvers < matlab.unittest.TestCase
    % Offline checks against the public INI recordings. No WSL dependency.
    properties
        Boundaries
        Deployment
        Sampling
    end
    methods (TestClassSetup)
        function readResults(test)
            root = fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(root))
            [test.Boundaries,f] = chapter2_08('off');
            delete(f)
            [test.Deployment,f] = chapter2_09('off');
            delete(f)
            [test.Sampling,f] = chapter2_10('off');
            delete(f)
        end
    end
    methods (Test)
        function sameStateDifferentConstraint(test)
            r = test.Boundaries;
            test.verifyNumElements(r.baseline.pair.runs,2)
            p = r.gates(r.gates.scenario=="approach",:);
            test.verifyGreaterThan(max(abs(p.y(p.mode=="soft"))),.10)
            test.verifyLessThanOrEqual(max(abs(p.y(p.mode=="sqp"))),.10+1e-6)
            test.verifyEqual(max(p.rejected),0)
        end
        function rejectUnreachableGate(test)
            r = test.Boundaries;
            p = r.gates(r.gates.scenario=="outside" & r.gates.mode=="sqp",:);
            test.verifyGreaterThan(r.minimumNextY,.10)
            test.verifyEqual(height(p),16)
            test.verifyTrue(all(p.exitcode=="first_gate_unreachable" & p.rejected & p.calls==0))
            test.verifyEqual(p.acc(1),-1.5)
        end
        function rejectedPlanIsNotExecution(test)
            r = test.Boundaries;
            for j=1:2
                a = r.pair.runs{j};
                row = r.summary(j,:);
                test.verifyEqual(max(0,max(abs(a.ey))-row.width),row.actual,'AbsTol',1e-10)
                test.verifyEqual(max(a.violation(~a.rejected & ~a.late)),row.acceptedGap)
                test.verifyEqual(sum(a.rejected),row.rejects)
            end
            test.verifyGreaterThan(row.predicted,1e-3)
            test.verifyLessThanOrEqual(row.acceptedGap,1e-6)
            test.verifyGreaterThan(row.rejects,0)
        end
        function derivativesAgree(test)
            d = test.Deployment.derivatives;
            test.verifyEqual(height(d),128)
            test.verifyLessThan(max(d{:,["model" "hand" "matlab" "generated"]},[],'all'),1e-11)
            test.verifyLessThan(max(d.difference),1e-7)
        end
        function replayAgainstCpp(test)
            r = test.Deployment;
            p = r.packets;
            test.verifyEqual(height(p),sum(r.summary.steps(r.summary.mode=="rti")))
            test.verifyLessThan(max(r.maxError),1e-7)
            a = r.pair.runs{2};
            idx = p.seed==2901;
            test.verifyEqual(p.cppAcc(idx),a.acc(1:end-1),'AbsTol',1e-11)
            test.verifyEqual(p.cppSteer(idx),a.steer(1:end-1),'AbsTol',1e-11)
            test.verifyLessThanOrEqual(max(a.calls),1)
        end
        function matchedConditionsAndTiming(test)
            r = test.Sampling;
            t = r.matched;
            test.verifyEqual(height(t),15)
            test.verifyEqual(unique(t.width),.24)
            test.verifyEqual(sum(t.contact),sum(r.summary.contacts))
            test.verifyEqual(sum(t.late),sum(r.summary.late))
            test.verifyLessThan(max(abs(t.meanTotal-t.meanPrep-t.meanFeedback)),1e-8)
            for j=1:2
                a = r.pair.runs{j};
                row = t(t.seed==2901 & t.method==r.pair.labels(j),:);
                ms = a.total(1:end-1);
                test.verifyEqual(sum(ms>40000),row.late)
                p95 = interp1(linspace(0,1,numel(ms)),sort(ms),.95);
                test.verifyEqual(p95,row.p95,'AbsTol',1e-7)
                [s,k] = unique(a.s,'stable');
                keep = [true; s(2:end)>cummax(s(1:end-1))];
                ey = interp1(s(keep),a.ey(k(keep)),28:.1:44);
                test.verifyEqual(100*sqrt(mean(ey.^2)),row.rmsCm,'AbsTol',1e-7)
            end
        end
        function previewAll(test)
            test.verifyEqual([test.Boundaries.lesson test.Deployment.lesson test.Sampling.lesson],8:10)
            for r={test.Boundaries,test.Deployment,test.Sampling}
                f = lab.racing.replay_benchmark(r{1}.pair,'off','',2);
                test.verifyTrue(isgraphics(f))
                delete(f)
            end
        end
    end
end
