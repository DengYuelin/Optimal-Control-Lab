classdef TestRaceDiagnosis < matlab.unittest.TestCase
    properties
        trial
    end
    methods (TestClassSetup)
        function courseRoot(test)
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))))
            test.trial = chapter3_25(false);
        end
    end
    methods (Test)
        function pairedInputs(test)
            r = test.trial;
            test.verifyEqual(r.lesson,25)
            s = r.summary;
            x = s{:,1:4};
            e = r.effects;
            test.verifyEqual(sum(x(e.base,:)~=x(e.trial,:),2),ones(height(e),1))
            for i = 1:height(s)
                test.verifyEqual(r.laps{i}.X(1,:),r.laps{1}.X(1,:))
            end
            test.verifyEqual(r.laps{1}.rows,r.laps{2}.rows)
            test.verifyEqual(r.laps{1}.rows(:,1:9),r.laps{5}.rows(:,1:9))
            test.verifyNotEqual(r.laps{1}.rows(:,2:3),r.laps{3}.rows(:,2:3))
            test.verifyEqual(r.laps{1}.rows,r.laps{9}.rows)
        end

        function gateIndependentOfDriver(test)
            r = test.trial;
            start = r.laps{1}.X(1,:);
            for i = find(isfinite(r.summary.lapS))'
                a = r.laps{i};
                test.verifyGreaterThan(min(a.wall),0)
                side = (a.X(end-1:end,1:2)-start(1:2))*[cos(start(3));sin(start(3))];
                test.verifyLessThan(side(1),0)
                test.verifyGreaterThanOrEqual(side(2),0)
                test.verifyGreaterThan(a.lapS,a.t(end-1))
                test.verifyLessThanOrEqual(a.lapS,a.t(end))
            end
            test.verifyEqual(r.summary.seenCm(5),r.summary.rmsCm(5),'AbsTol',1e-9)
            test.verifyGreaterThan(r.summary.rmsCm(6)-r.summary.seenCm(6),5)
            road = lab.racing.traffic_road();
            b = r.laps{3};
            test.verifyEqual(b.wall,lab.racing.body_gap(road.grid,b.X(:,1:3)),'AbsTol',1e-10)
        end

        function failedLapHasNoTime(test)
            r = test.trial;
            test.verifyEqual(r.summary.status([1 5 9 10]),["finished";"finished";"contact";"finished"])
            test.verifyTrue(isnan(r.summary.lapS(9)))
            test.verifyLessThanOrEqual(r.laps{9}.wall(end),0)
            test.verifyGreaterThan(min(r.laps{9}.wall(1:end-1)),0)
            test.verifyTrue(isnan(r.effects.deltaS(r.effects.trial==9)))
            test.verifyGreaterThan(r.effects.deltaS(3),9)
            test.verifyLessThan(r.effects.deltaCm(3),0)
        end

        function fixedLeaderAndScoringWindow(test)
            r = test.trial;
            for j = [1 3]
                test.verifyEqual(r.runs{j}.leader,r.runs{j+1}.leader)
                test.verifyEqual(r.runs{j}.t,r.runs{j+1}.t)
            end
            test.verifyEqual(r.traffic.gainM([2 4]),diff(reshape(r.traffic.progressM,2,[]))')
            test.verifyGreaterThan(r.traffic.gainM(2),5)
            test.verifyLessThan(abs(r.traffic.gainM(4)),.1)
            test.verifyGreaterThan(min(r.traffic.gapM),0)
        end

        function alignForecastAndQueue(test)
            r = test.trial;
            t = r.timeline;
            test.verifyEqual(t.predS-t.t,.48*ones(height(t),1),'AbsTol',1e-10)
            test.verifyEqual(t.applyS-t.t,.08*ones(height(t),1),'AbsTol',1e-10)
            test.verifyEqual(t.executed,t.acc)
            test.verifyEqual(t.appliedAcc(3:end),t.acc(1:end-2))
            i = find(t.action=="abort",1);
            test.verifyLessThan(t.passGap(i),0)
            test.verifyGreaterThan(t.exitGap(i),0)
            test.verifyEqual(t.appliedAcc(i),0)
            test.verifyLessThan(t.acc(i),0)
            test.verifyGreaterThan(t.truthM(i)-t.forecastM(i),.30)
        end
    end
end
