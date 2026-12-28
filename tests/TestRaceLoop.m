classdef TestRaceLoop < matlab.unittest.TestCase
    % Geometry, anchoring, outliers, causal loop detection and reconstructed maps.
    methods (TestClassSetup)
        function courseRoot(test)
            root = fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(root))
        end
    end
    methods (Test)
        function exactChainAndWrappedYaw(test)
            x = [2 3 pi/2;2 4 pi;1 4 3*pi/2;1 3 2*pi;2 3 5*pi/2];
            [y,report] = lab.racing.loop_optimize(x,5,[0 0 0],false);
            test.verifyEqual(y,x,'AbsTol',1e-12)
            test.verifyLessThan(report.finalCost,1e-16)
            test.verifyError(@() lab.racing.loop_optimize(x,1,[0 0 0],false),'lab:LoopFrame')
        end

        function analyticStraightChain(test)
            % Four edge lengths and the loop absorb a 10 cm discrepancy.
            % The anchor is rotated by 90 degrees and cannot move.
            x = [ones(5,1)*3 (0:4)' repmat(pi/2,5,1)];
            [y,report] = lab.racing.loop_optimize(x,5,[3.9 0 0],false);
            gap = .1*.04^2/(4*.025^2+.04^2);
            test.verifyEqual(y(1,:),x(1,:))
            test.verifyEqual(y(end,:),[3 3.9+gap pi/2],'AbsTol',1e-10)
            test.verifyEqual(diff(y(:,2)),repmat((3.9+gap)/4,4,1),'AbsTol',1e-10)
            test.verifyLessThan(report.finalCost,report.initialCost)
        end

        function forcedBadEdge(test)
            x = [(0:100)'*.25 zeros(101,2)];
            [sq,fit] = lab.racing.loop_optimize(x,81,[0 0 0],false);
            [rb,loss] = lab.racing.loop_optimize(x,81,[0 0 0],true);
            test.verifyLessThan(sq(81,1),1)
            test.verifyGreaterThan(rb(81,1),19)
            test.verifyLessThan(loss.finalWeight,.001)
            test.verifyEqual(fit.finalWeight,1)
            test.verifyLessThan(loss.finalCost,loss.initialCost)
            test.verifyEqual(rb(end,1)-rb(81,1),5,'AbsTol',1e-9)
        end

        function originalCollisionIsNotALap(test)
            [z,~,s] = lab.racing.lidar_log();
            a = lab.racing.slam_frontend(z,s);
            g = lab.racing.loop_graph(a,s);
            test.verifyFalse(g.verified)
            test.verifyEqual(g.after,a.pose)
            test.verifyEmpty(g.falsePose)
            test.verifyEqual(g.frame,numel(s.t))
        end

        function firstConfirmedReturnAndCausalPrefix(test)
            [z,s] = lab.racing.explore_log();
            a = lab.racing.slam_frontend(z,s);
            g = lab.racing.loop_graph(a,s);
            test.verifyTrue(g.verified)
            test.verifyEqual(g.frame,1176)
            test.verifyGreaterThanOrEqual(g.evidence.streak(end),3)
            test.verifyGreaterThanOrEqual(g.measurement(1),0)
            test.verifyLessThan(g.evidence.match(end-1,1),0)
            % The prefix ending one frame earlier cannot yet prove a return.
            k = g.frame-1;
            early = struct('key',a.key(a.key<=k),'pose',a.pose(1:k,:));
            short = struct('angle',s.angle,'range',s.range(1:k,:),'t',s.t(1:k));
            no = lab.racing.loop_graph(early,short);
            test.verifyFalse(no.verified)
            test.verifyEqual(no.before,no.after)
            % Replacing all later measurements cannot change the decision.
            s.range(g.frame+1:end,:) = NaN;
            a.pose(g.frame+1:end,:) = 1e3;
            later = lab.racing.loop_graph(a,s);
            test.verifyEqual(later.frame,g.frame)
            test.verifyEqual(later.after,g.after,'AbsTol',1e-11)
            test.verifyEqual(g.after(1,:),[0 0 0])
            test.verifyLessThan(g.solve.finalCost,g.solve.initialCost)
            test.verifyGreaterThan(g.evidence.priorM(g.falseFrame),6)
        end

        function sameObservationsDifferentGraphs(test)
            r = chapter3_13(false);
            test.verifyEqual(r.summary.method,["before";"after";"falsePose";"robust"])
            test.verifyEqual(r.summary.positionCm,[28.064;6.528;421.43;49.686],'AbsTol',.3)
            test.verifyLessThan(r.summary.endCm(2),2)
            test.verifyEqual(r.maps.after.x,r.maps.before.x)
            test.verifyEqual(r.maps.after.y,r.maps.falsePose.y)
            test.verifyGreaterThan(nnz(r.maps.before.occupied~=r.maps.after.occupied),100)
        end
    end
end
