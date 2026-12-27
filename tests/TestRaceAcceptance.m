classdef TestRaceAcceptance < matlab.unittest.TestCase
    % Verify the offline record against the deployment and sampling contract.
    properties
        transfer
        blind
        audit
    end
    methods (TestClassSetup)
        function prepare(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root))
            [t.transfer,f] = chapter2_17('off');
            delete(f)
            [t.blind,f] = chapter2_19('off');
            delete(f)
            [t.audit,f] = chapter2_20('off');
            delete(f)
        end
    end
    methods (Test)
        function completeTrainingAndPolicyReplay(t)
            r = t.transfer;
            t.verifyEqual(height(r.original),4)
            t.verifyEqual(r.training.steps(end),1440000)
            for arm = r.arms
                a = r.domains(r.domains.arm==arm,:);
                t.verifyEqual(a.steps,8000*(1:180)')
                t.verifyEqual(a.updates,1000*(1:180)'-500)
                score = 5*a.validationFinish+(2+a.validationSpeed).*a.validationProgress;
                [~,idx] = max(score);
                t.verifyEqual(find(a.selected,1,'last'),idx)
                if arm=="joint"
                    t.verifyGreaterThan(mean(a.delayedFraction),.25)
                    t.verifyLessThan(min(a.minServo),.7)
                    t.verifyGreaterThan(max(a.maxServo),1.2)
                else
                    t.verifyEqual(max(a.delayedFraction),0)
                    t.verifyEqual([min(a.minServo) max(a.maxServo)],[1 1])
                end
                t.verifyEqual(any(a.lowGripFraction>0),arm~="fixed")
            end
            t.verifyEqual(r.parity.vectors,2048*ones(3,1))
            t.verifyLessThan(max(r.parity{:,3:4},[],'all'),1e-4)
            t.verifyEqual(sum(r.summary.calls),25883)
            t.verifyLessThan(max(r.summary{:,["angleError","accelError"]},[],'all'),1e-4)
            t.verifyEqual(r.completed,[2 2 2;0 1 2;2 0 2;1 1 2;1 2 2])
        end

        function actuationUsesOneTickFifo(t)
            for pair = {t.transfer.pair,t.audit.pair}
                for j = 1:2
                    a = pair{1}.runs{j};
                    t.verifyEqual(sum(a.late),0)
                    t.verifyEqual([a.sent(1),a.brake(1)],[0 0])
                    % Terminal samples report state only, no next action.
                    t.verifyEqual(a.sent(2:end-1),a.steer(1:end-2),'AbsTol',1e-8)
                    t.verifyEqual(a.brake(2:end-1),max(-6,min(6,a.acc(1:end-2))),'AbsTol',1e-8)
                    t.verifyEqual(a.brake(2),6)
                    t.verifyEqual(a.t(end),round(a.t(end),2),'AbsTol',1e-8)
                end
            end
        end

        function blindBudgetAndLearning(t)
            r = t.blind;
            t.verifyEqual([height(r.original),height(r.summary)],[36 40])
            t.verifyEqual(r.budget.used,1100*ones(20,1))
            t.verifyEmpty(intersect(r.summary.seed,r.practice.seed))
            t.verifyEqual(r.budget.contact(r.budget.method=="sac"),[7;7])
            t.verifyEqual(r.adapt.updates,[137;137])
            t.verifyEqual([r.experience.trained,r.experience.teacherQueries],[1440000 48950])
            q = r.summary;
            t.verifyEqual(q.status(q.mode=="sac" & q.stage=="first"),["contact";"contact"])
            t.verifyEqual(q.valid(q.mode=="sac" & q.stage=="post"),[35.56;36.44],'AbsTol',1e-8)
            t.verifyEqual(q.valid(q.mode=="speed"),[37.48;37.48;37.68;37.68],'AbsTol',1e-8)
            t.verifyEqual(r.outcomes.finished,[14;11])
            t.verifyLessThan(abs(r.matched.entryDifference(2)),.01)
            t.verifyGreaterThan(min(r.matched.extraPeakDeg),18)
            t.verifyGreaterThan(min(r.matched.extraSectorS),.21)
        end

        function bracketAndFailureReplay(t)
            r = t.audit;
            t.verifyEqual(height(r.search),53)
            t.verifyEqual(r.boundary.mu(1)-r.boundary.mu(2),(.75-.48)/2^5,'AbsTol',1e-10)
            t.verifyEqual(r.regression.status,r.boundary.status)
            t.verifyEqual(r.regression.seconds,r.boundary.seconds)
            t.verifyLessThan(max(r.regression.maxDiff),1e-5)
            t.verifyEqual(r.factors.status,["contact";"contact";"finished";"finished"])
            a = r.factors{:,["seed","mu","delay","bias","servo"]};
            t.verifyEqual(sum(a~=a(1,:),2),[0;1;1;1])
            t.verifyEqual(r.pair.runs{2}.t(end),17.40,'AbsTol',1e-8)
            t.verifyLessThan(mean(r.pair.runs{2}.yh-r.pair.runs{2}.ey),-.07)
        end

        function independentRiskEstimate(t)
            r = t.audit;
            t.verifyEqual(r.mc(:,r.population.Properties.VariableNames),r.population)
            t.verifyEmpty(intersect(r.mc.seed,r.search.seed))
            t.verifyEqual(numel(unique(r.mc.seed)),128)
            t.verifyEqual(sum(r.mc.status=="contact"),59)
            t.verifyEqual(r.summary.failures,[59;38;12;9])
            t.verifyEqual(r.summary.rate(1),59/128)
            t.verifyEqual(r.summary.lower95(1),.37698,'AbsTol',1e-5)
            t.verifyEqual(r.summary.upper95(1),.54717,'AbsTol',1e-5)
            t.verifyNotEqual(r.summary.rate(1),mean(r.search.status=="contact"))
            t.verifyTrue(all(r.mc.maxJump(r.mc.status=="finished")<.6))
        end
    end
end
