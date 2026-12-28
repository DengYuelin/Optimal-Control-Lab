classdef TestRaceDetour < matlab.unittest.TestCase
    % Separate the observed map, point connectivity and path feasibility.
    properties
        half
        full
    end
    methods (TestClassSetup)
        function courseRoot(test)
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))))
            test.half = lab.racing.detour_scene("half");
            test.full = lab.racing.detour_scene("full");
        end
    end
    methods (Test)
        function hiddenBackFace(test)
            open = lab.racing.detour_scene("open");
            test.verifyFalse(any(open.new,'all'))
            test.verifyEqual(open.base,test.full.base)
            test.verifyEqual(open.start,test.half.start)
            test.verifyEqual(open.goal,test.full.goal)
            for scene = [test.half test.full]
                test.verifySize(scene.scan.range,[1 1080])
                test.verifyTrue(any(scene.new,'all'))
                test.verifyEqual(scene.grid.free,open.grid.free & ~scene.new)
                test.verifyTrue(all(scene.truth.occupied(scene.new)))
                test.verifyTrue(any(scene.grid.free & ~scene.truth.free,'all'))
            end
            test.verifyGreaterThan(nnz(test.full.new),nnz(test.half.new))
        end

        function pointRouteAndRejection(test)
            % Removing all scoring state cannot change the plan.
            input = rmfield(test.half,{'truth','new','scan','block','base','after'});
            a = lab.racing.detour_search(input,"astar");
            test.assertEqual(a.status,"found")
            test.verifyEqual(a.nodes(1,1:3),input.start)
            steps = abs(diff(a.nodes(:,1:2)))/input.grid.cell;
            test.verifyEqual(max(steps,[],2),ones(size(steps,1),1),'AbsTol',1e-9)
            test.verifyGreaterThan(a.raw.minM,0)
            test.verifyLessThan(a.raw.endM,input.goalM)
            test.verifyEqual(a.raw.reason,"steering")
            test.verifyTrue(a.smooth.accepted)
            test.verifyGreaterThan(min(diff(a.smooth.s)),0)
            test.verifyLessThan(a.smooth.endM,1e-8)
            test.verifyLessThan(a.smooth.endRad,1e-8)
            other = input;
            other.goal(3) = other.goal(3)+pi/2;
            r = lab.racing.detour_review(other,a.nodes,false);
            test.verifyGreaterThan(r.endRad,input.goalRad)
        end

        function smoothingCannotReplaceChecks(test)
            r = chapter3_19(false);
            test.verifyEqual(r.geometry.reason,["steering";"steering";"ok";"footprint"])
            test.verifyLessThan(r.strong.lengthM,r.partial.smooth.lengthM)
            test.verifyLessThan(r.strong.minM,0)
            test.verifyGreaterThan(r.partial.smooth.minM,0)
            test.verifyGreaterThan(r.stop.reserveM,0)
            test.verifyGreaterThan(r.stop.minM,0)
            test.verifyEqual(r.stop.status,"stopped")
            test.verifyEqual(r.stop.v(end),0,'AbsTol',1e-12)
            test.verifyEqual(r.stop.s(end),1.6*.04+1.6^2/7,'AbsTol',1e-9)
        end

        function bicyclePrimitives(test)
            input = rmfield(test.half,'truth');
            d = lab.racing.detour_search(input,"hybrid");
            test.assertEqual(d.status,"found")
            p = lab.racing.sim1_parameters();
            p.dt = .25;
            for j = 2:size(d.nodes,1)
                next = lab.racing.bicycle([d.nodes(j-1,1:3) 1],[d.nodes(j,4) 0],p);
                test.verifyEqual(next(1:3),d.nodes(j,1:3),'AbsTol',1e-10)
            end
            test.verifyLessThanOrEqual(d.raw.endM,input.goalM)
            test.verifyLessThanOrEqual(d.raw.endRad,input.goalRad)
            test.verifyTrue(d.raw.accepted)
            test.verifyTrue(d.smooth.accepted)
            test.verifyGreaterThan(min(diff(d.smooth.s)),0)
            test.verifyGreaterThan(min(lab.racing.body_gap(test.half.truth,d.smooth.pose,input.margin)),0)
        end

        function noPathIsDifferentFromTimeout(test)
            for mode = ["astar" "hybrid"]
                blocked = lab.racing.detour_search(test.full,mode);
                timeout = lab.racing.detour_search(test.half,mode,0);
                test.verifyEqual(blocked.status,"exhausted")
                test.verifyEqual(timeout.status,"budget")
                test.verifyEmpty(blocked.nodes)
                test.verifyEmpty(timeout.smooth)
            end
        end
    end
end
