classdef TestChapter1CartAdvanced < matlab.unittest.TestCase
    % Sampling and policy evaluation on the original stopping cart.
    properties (Access=private)
        safety
        sac
    end

    methods (TestClassSetup)
        function runLessons(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            state = rng;
            [t.safety,f] = chapter1_20('off');
            t.addTeardown(@delete,f)
            [t.sac,g] = chapter1_23('off');
            t.addTeardown(@delete,g)
            t.assertEqual(rng,state)
        end
    end

    methods (Test)
        function cbfProjectsTheActualProposal(t)
            r = t.safety;
            z = r.runs(1,2);
            x = z.X(:,1:end-1);
            raw = min(r.limit,max(-r.limit,-r.K*x));
            v = min(x(2,:),0);
            h = x(1,:)-v.^2/(2*r.limit);
            derivative = x(2,:)-v.*z.U/r.limit;
            t.verifyEqual(z.proposed,raw,AbsTol=1e-12)
            t.verifyEqual(z.U,max(raw,z.lower),AbsTol=1e-12)
            t.verifyLessThanOrEqual(max(abs(z.U)),r.limit)
            t.verifyGreaterThanOrEqual(min(derivative+r.rate*h),-1e-12)
            changed = z.U-raw>1e-9;
            t.verifyTrue(any(changed))
            t.verifyLessThan(max(abs(derivative(changed)+r.rate*h(changed))),1e-10)
            t.verifyLessThan(r.runs(1,1).minPosition,0)
            t.verifyGreaterThan(z.minPosition,0)
        end

        function holdingACbfCommandCanLoseTheBackup(t)
            r = t.safety;
            z = r.runs(2,2);
            t.verifyGreaterThan(z.margin(2),0)
            t.verifyLessThan(z.margin(3),0)
            t.verifyGreaterThan(z.X(1,3),0)
            t.verifyGreaterThan(z.lower(3),r.limit)
            t.verifyEqual(z.U(3),r.limit,AbsTol=1e-12)
            t.verifyLessThan(z.minPosition,0)
            b = r.runs(2,3);
            t.verifyGreaterThan(b.U(2),z.U(2))
            t.verifyGreaterThanOrEqual(b.minMargin,-1e-10)
            t.verifyGreaterThanOrEqual(b.minPosition,-1e-10)
            t.verifyFalse(b.lost)
        end

        function backupCannotUndoALateStart(t)
            z = t.safety.tooLate;
            t.verifyTrue(z.lost)
            t.verifyTrue(isinf(z.lower(1)))
            t.verifyEqual(z.U(1),t.safety.limit,AbsTol=1e-12)
            t.verifyEqual(z.minPosition,-0.075,AbsTol=1e-12)
            b = t.safety.between;
            t.verifyGreaterThan(min(b.p([1 end])),0)
            t.verifyEqual(b.minP,-0.005,AbsTol=1e-12)
            t.verifyEqual(min(b.p),b.minP,AbsTol=1e-12)
        end

        function bufferContainsPhysicalTransitions(t)
            s = t.sac;
            a = s.learned(1);
            tr = a.buffer;
            x = tr(1:2,:);
            u = tr(3,:);
            t.verifyEqual(tr(5:6,:),s.plant.step(x,u),AbsTol=1e-12)
            t.verifyEqual(tr(4,:),-0.5*(sum(x.*(s.Q*x),1)+s.R*u.^2),AbsTol=1e-12)
            t.verifyGreaterThan(a.transitions,size(tr,2))
            t.verifyGreaterThan(norm(a.critic(:,1)-a.critic(:,2)),0)
            t.verifyGreaterThan(norm(a.critic-a.target),0)
            t.verifyGreaterThan(norm(a.history(1,1:2)-a.history(end,1:2)),1)
        end

        function policyTracksDiscountedRiccatiSolution(t)
            s = t.sac;
            t.verifyEqual(-s.learned(1).theta,s.Kdiscount,AbsTol=0.02)
            t.verifyEqual(-s.learned(2).theta,s.Kdiscount,AbsTol=0.02)
            t.verifyEqual([s.learned.sigma],s.exactStd,RelTol=0.1)
            t.verifyGreaterThan(s.learned(2).entropy,s.learned(1).entropy)
            t.verifyEqual(s.runs(3).meanJ,s.runs(2).meanJ,AbsTol=1e-3)
            t.verifyGreaterThan(s.runs(6).meanJ,s.runs(5).meanJ)
            t.verifyGreaterThan(s.runs(5).meanJ,s.runs(3).meanJ)
        end

        function returnsAndMatchedActionDraws(t)
            s = t.sac;
            x = s.runs(5);
            y = s.runs(6);
            e1 = (x.U-s.learned(1).theta*x.X(:,1:end-1))/s.learned(1).sigma;
            e2 = (y.U-s.learned(2).theta*y.X(:,1:end-1))/s.learned(2).sigma;
            t.verifyEqual(e1,e2,AbsTol=1e-12)
            t.verifyEqual(x.J(1),-sum(x.reward.*s.gamma.^(0:numel(x.U)-1)),AbsTol=1e-10)
            q = s.probe;
            [~,now] = max(q.reward);
            [~,later] = max(q.critic);
            t.verifyEqual(q.force(now),0,AbsTol=1e-12)
            t.verifyEqual(q.force(later),s.learned(1).theta*s.x0,AbsTol=0.13)
            t.verifyLessThan(max(abs(q.critic-q.rollout)),0.2)
        end
    end
end
