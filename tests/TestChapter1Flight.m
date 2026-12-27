classdef TestChapter1Flight < matlab.unittest.TestCase
    % The same outer loop supplies the MPCC, GP and terminal sample studies.
    properties (Access=private)
        track
        learning
    end
    methods (TestClassSetup)
        function runBoth(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            tmp = t.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            before = rng;
            book = run_lab(["1.21" "1.22"],tmp.Folder);
            t.verifyEqual(before,rng)
            t.verifyNumElements(book,23)
            t.verifyTrue(all(isfile(fullfile(tmp.Folder,["chapter1_21.png","chapter1_22.png"]))))
            t.verifyError(@() run_lab("1.24"),'lab:Chapters')
            t.track = book{21};
            t.learning = book{22};
        end
    end
    methods (Test)
        function geometryHasNoClock(t)
            s = [0 .21 .5 .76 1];
            [p,d1,d2,d3,d4] = lab.flight.path(s);
            t.verifyEqual(p(:,[1 end]),[0 6;0 0;1 2],AbsTol=1e-12)
            h = 1e-6;
            [b,c,d,e] = lab.flight.path(s+h);
            [B,C,D,E] = lab.flight.path(s-h);
            t.verifyEqual([b-B c-C d-D e-E]/(2*h),[d1 d2 d3 d4],AbsTol=1e-6)
            [projected,dist] = lab.flight.project(p);
            t.verifyEqual(projected,s,AbsTol=1e-9)
            t.verifyLessThan(max(dist),1e-8)
        end
        function samePlantAndCommandBounds(t)
            for i = 1:numel(t.track.runs)
                a = t.track.runs(i);
                c = t.track.settings;
                c.wind = t.track.summary.wind(i);
                t.verifyEqual(a.X(:,1),c.start,AbsTol=1e-12)
                y = lab.flight.fly_step(a.X(:,1:end-1),a.U,c);
                t.verifyEqual(y,a.X(:,2:end),AbsTol=1e-11)
                t.verifyEqual(a.U,[a.plans.u],AbsTol=1e-12)
                t.verifyLessThanOrEqual(max(vecnorm(a.U)),c.maxInput+1e-8)
                t.verifyEqual(a.valid,a.reached && a.peak<=c.radius)
            end
        end
        function windIsHiddenAtDecisionTime(t)
            c = lab.flight.mission();
            x = [lab.flight.path(.45);1;0;0];
            a = lab.flight.plan(x,1,c);
            y = lab.flight.fly_step(x,a.u,c);
            c.wind = -1;
            b = lab.flight.plan(x,1,c);
            t.verifyEqual(a.u,b.u,AbsTol=1e-12)
            t.verifyGreaterThan(norm(y-lab.flight.fly_step(x,a.u,c)),0.1)
            t.verifyEqual(a.final,a.target,AbsTol=1e-10)
        end
        function objectiveChangesTheTimeline(t)
            r = t.track;
            t.verifyTrue(all(r.summary.valid(1:6)))
            t.verifyGreaterThan(r.runs(6).s(11)-r.runs(4).s(11),0.03)
            t.verifyGreaterThan(r.runs(3).effort,r.runs(2).effort)
            t.verifyEqual(string(r.summary.objective(4:6)),["Clock";"MPCC 3";"MPCC 6"])
        end
        function diagnoseBreach(t)
            r = t.track;
            a = r.runs(7);
            d = r.audit;
            k = d.breach;
            t.verifyFalse(a.valid)
            t.verifyEqual(a.empty,0)
            t.verifyEqual(k,find(a.distance(2:end)>r.settings.radius,1))
            t.verifyLessThan(d.predictedDistance(k),r.settings.radius)
            t.verifyEqual(d.accelerationResidual,lab.flight.disturbance(a.X(1,1:end-1),2),AbsTol=1e-10)
            t.verifyTrue(all(d.horizons.maxDistance>r.settings.radius))
            t.verifyError(@() lab.flight.remember(a,r.settings),'lab:FlightHistory')
        end
        function valueIsAnExecutedSuffix(t)
            r = t.learning;
            m = r.memory;
            t.verifyTrue(r.first.valid)
            t.verifyEqual(m.X,r.first.X,AbsTol=1e-12)
            t.verifyEqual(-diff(m.V),m.stage,AbsTol=1e-10)
            t.verifyEqual(m.V(end),0)
            t.verifyGreaterThan(m.V(1),r.first.duration)
            t.verifyLessThan(max(vecnorm(r.trueWind-r.estimated)),0.01)
        end
        function terminalStatesAndValuesArePaired(t)
            r = t.learning;
            t.verifyTrue(all(r.summary.valid))
            t.verifyTrue(all(r.summary.emptySets==0))
            for i = 3:6
                plans = r.runs(i).plans;
                idx = [plans.source];
                keep = idx>0;
                t.verifyGreaterThan(nnz(keep),10)
                t.verifyEqual([plans(keep).final],r.memory.X(:,idx(keep)),AbsTol=1e-9)
                t.verifyEqual([plans(keep).value],r.memory.V(idx(keep)),AbsTol=1e-10)
            end
            t.verifyGreaterThan(norm(r.runs(4).U(:,1:20)-r.runs(6).U(:,1:20),'fro'),1e-3)
            t.verifyEqual(r.summary.useGP,repmat([false;true],3,1))
        end
        function windCanInvalidateHistory(t)
            r = t.learning;
            t.verifyTrue(all(r.same.valid))
            t.verifyLessThan(max(r.same.stepDefect),1e-12)
            t.verifyTrue(any(r.shifted.valid) && any(~r.shifted.valid))
            t.verifyGreaterThan(max(r.shifted.peak),r.settings.radius)
        end
        function inspectAPairOfRecordedFlights(t)
            fig = lab.flight.replay(t.learning,[5 6],struct('time',2.3,'visible','off'));
            t.addTeardown(@delete,fig)
            t.verifyNumElements(findall(fig,'Type','axes'),2)
        end
    end
end
