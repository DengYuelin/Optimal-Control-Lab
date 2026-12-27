classdef TestChapter1Constrained < matlab.unittest.TestCase
    % Check the actual plans and recorded controls, including failed draws.
    properties (Access=private)
        al
        sqp
        rti
        mppi
    end

    methods (TestClassSetup)
        function runLessons(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            before = rng;
            [t.al,f] = chapter1_16('off'); delete(f)
            [t.sqp,f] = chapter1_17('off'); delete(f)
            [t.rti,f] = chapter1_18('off'); delete(f)
            [t.mppi,f] = chapter1_19('off'); delete(f)
            t.assertEqual(rng,before)
        end
    end

    methods (Test)
        function derivativeAndCondensedPredictions(t)
            p = t.al.p;
            U = t.al.al.U;
            q = lab.constrained.prepare(p,U);
            dx = [0.1;-0.2];
            du = cos(1:numel(U));
            h = 1e-5;
            a = p; b = p;
            a.x0 = p.x0+h*dx;
            b.x0 = p.x0-h*dx;
            plus = lab.constrained.rollout(a,U+h*du);
            minus = lab.constrained.rollout(b,U-h*du);
            F = (plus.X(:,2:end)-minus.X(:,2:end))/(2*h);
            t.verifyEqual(q.T*dx+q.S*du',F(:),AbsTol=1e-6)
            t.verifyGreaterThan(min(eig(q.H)),0)
        end

        function boundIsNotTheCorridor(t)
            r = t.al;
            t.verifyGreaterThan(max(abs(r.request)),r.p.limit)
            t.verifyLessThanOrEqual(max(r.summary.peak),r.p.limit+1e-10)
            t.verifyGreaterThan(r.clipped.violation,0.2)
            t.verifyGreaterThan(r.box.violation,0.05)
            t.verifyLessThan(r.penalty(end).violation,r.penalty(1).violation)
            t.verifyGreaterThan(r.penalty(end).violation,r.al.violation)
        end

        function alMultipliersAndScore(t)
            r = t.al;
            a = r.al;
            t.verifyLessThan(a.violation,1e-6)
            t.verifyGreaterThan(min(max(a.lambda,[],2)),0)
            t.verifyGreaterThanOrEqual(min(a.lambda,[],'all'),0)
            g = [a.error;-a.error]-r.p.width;
            t.verifyLessThan(max(abs(a.lambda.*g),[],'all'),1e-4)
            t.verifyEqual(a.J,lab.getCost(a.X,a.U,r.p),AbsTol=1e-10)
            t.verifyEqual(a.history.rho(2:end),2*a.history.rho(1:end-1))
        end

        function linearQpOptimality(t)
            a = t.sqp.linear;
            t.verifyEqual(a.stop,"linear QP solved")
            t.verifyLessThan(a.first.primal,1e-8)
            t.verifyLessThan(a.first.stationarity,1e-8)
            t.verifyLessThan(a.first.complementarity,1e-8)
            t.verifyGreaterThanOrEqual(min(a.first.lambda),-1e-9)
            t.verifyEqual(a.X,a.first.localX,AbsTol=1e-9)
        end

        function feasibleLinearizationCanFailOnReplay(t)
            r = t.sqp;
            t.verifyEqual(r.once.stop,"iteration limit")
            t.verifyLessThan(r.once.first.primal,1e-9)
            t.verifyGreaterThan(r.once.violation,0.05)
            t.verifyEqual(r.once.U,r.linear.U,AbsTol=1e-8)
            t.verifyEqual(r.sqp.stop,"converged")
            t.verifyLessThan(r.sqp.violation,1e-6)
            t.verifyEqual(r.sqp.U,t.al.al.U,AbsTol=1e-4)
            t.verifyEqual(r.sqp.J,t.al.al.J,AbsTol=1e-4)
        end

        function unreachableGateHasCertificate(t)
            a = t.sqp.unreachable;
            t.verifyEqual(a.stop,"first gate unreachable")
            t.verifyGreaterThan(a.reach(1),a.gate(2))
            t.verifyEmpty(a.history)
        end

        function rtiUsesTheMeasurementAfterPreparation(t)
            r = t.rti;
            k = find(r.wind~=0,1);
            a = r.rti;
            w = a.snapshot;
            t.verifyEqual(w.k,k+1)
            t.verifyEqual(a.innovation(:,1:k),zeros(2,k),AbsTol=1e-12)
            t.verifyEqual(a.innovation(:,k+1),[r.p.dt^2/2;r.p.dt]*r.wind(k),AbsTol=1e-12)
            before = w.problem;
            before.x0 = w.predicted;
            q = lab.constrained.prepare(before,w.initial);
            changed = lab.constrained.feedback(q,w.x0);
            unchanged = lab.constrained.feedback(q,w.predicted);
            t.verifyEqual(a.U(w.k),changed.U(1),AbsTol=1e-8)
            t.verifyGreaterThan(norm(changed.U-unchanged.U),1e-4)
            t.verifyEqual(a.passes,ones(size(r.wind)))
            t.verifyTrue(all(a.status=="one QP"))
            t.verifyTrue(all(r.sqp.status=="converged"))
            t.verifyGreaterThan(mean(r.sqp.passes),1)
            t.verifyGreaterThan(a.violation,r.sqp.violation)
            t.verifyLessThan(a.violation,r.open.violation)
        end

        function weightedUpdateAndPairedNoise(t)
            r = t.mppi;
            a = r.examples(end).snapshot;
            d = a.draw;
            t.verifyEqual(d.fallback,"none")
            t.verifyEqual(r.examples(1).snapshot.draw.noise,d.noise(:,1:r.budgets(1)))
            t.verifyTrue(any(~d.valid) && any(d.valid))
            t.verifyEqual(d.weights(~d.valid),zeros(1,nnz(~d.valid)))
            J = d.J(d.valid);
            z = exp(-(J-min(J))/d.temperature);
            t.verifyEqual(d.weights(d.valid),z/sum(z),AbsTol=1e-12)
            limit = a.problem.limit;
            expected = min(limit,max(-limit,a.initial+d.weights*d.noise'));
            t.verifyEqual(d.U,expected,AbsTol=1e-10)
            t.verifyEqual(r.examples(end).U(a.k),expected(1),AbsTol=1e-10)
            for i = [1 find(d.valid,1)]
                u = min(limit,max(-limit,a.initial+d.noise(:,i)'));
                run = lab.constrained.rollout(a.problem,u);
                t.verifyEqual(run.X(1,:)',d.Y(:,i),AbsTol=1e-10)
                t.verifyEqual(run.J,d.J(i),AbsTol=1e-9)
            end
        end

        function mppiDoesNotDiscardBadFlights(t)
            r = t.mppi;
            t.verifyEqual(r.wind,t.rti.wind)
            t.verifyEqual(r.sqp.U,t.rti.sqp.U,AbsTol=1e-10)
            for j = 1:numel(r.budgets)
                s = r.trials(r.trials.samples==r.budgets(j),:);
                t.verifyEqual(s.seed,r.seeds')
                t.verifyEqual(r.summary.medianJ(j+1),median(s.J))
                t.verifyEqual(r.summary.feasible(j+1),sum(s.violation<=1e-6))
                t.verifyGreaterThan(sum(s.emptyDraws),0)
            end
        end

        function emptyBatchIsFlagged(t)
            p = t.sqp.p;
            p.x0 = [0.33;1];
            stream = RandStream('mt19937ar','Seed',7);
            d = lab.constrained.mppi(p,p.Uref,32,stream);
            t.verifyFalse(any(d.valid))
            t.verifyFalse(any(d.weights))
            t.verifyNotEqual(d.fallback,"none")
            t.verifyLessThanOrEqual(max(abs(d.U)),p.limit)
        end
    end
end
