classdef TestRaceGrid < matlab.unittest.TestCase
    % Occupancy evidence, rear-axle geometry and full strip contacts.
    methods (TestClassSetup)
        function courseRoot(test)
            root = fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(root))
        end
    end
    methods (Test)
        function raysVoteOncePerFrame(test)
            % Duplicate rays plus a more distant return on the same bearing:
            % the nearer hit cannot be overwritten by a crossing in this frame.
            a = struct('angle',[0;0;0],'range',[.5 .5 1.5]);
            g = lab.racing.grid_map([0 0 0],a,.5,3,[0 3 0 1]);
            test.verifyEqual(g.logOdds(1,:),[g.miss g.hit g.miss g.hit 0 0],'AbsTol',1e-13)
            test.verifyFalse(any(g.free(2,:) | g.occupied(2,:)))
            a.range = repmat(a.range,20,1);
            g = lab.racing.grid_map(zeros(20,3),a,.5,3,[0 3 0 1]);
            test.verifyEqual(g.logOdds(1,:),[-4 4 -4 4 0 0])
        end

        function mountAndCornerCrossings(test)
            p = lab.racing.sim1_parameters();
            arm = p.lr+p.lidarX;
            a = struct('angle',0,'range',1);
            g = lab.racing.grid_map([.25 .25 pi/2],a,.5,2,[0 2 0 2]);
            test.verifyEqual(g.logOdds(:,1),[0;g.miss;g.miss;g.hit],'AbsTol',1e-13)
            % Enter only diagonal cells when a ray crosses a grid corner.
            a.range = sqrt(2);
            g = lab.racing.grid_map([.25 .25 pi/4]-arm*[cos(pi/4) sin(pi/4) 0],...
                a,.5,2,[0 2 0 2]);
            test.verifyEqual(g.logOdds,diag([g.miss g.miss g.hit 0]),'AbsTol',1e-13)
        end

        function clippedAndMissingRays(test)
            a = struct('angle',[0;pi/2;-pi/3;pi],'range',[8 NaN 0 Inf]);
            g = lab.racing.grid_map([0 0 0],a,.5,1,[0 3 0 1]);
            test.verifyEqual(g.logOdds(1,:),[g.miss g.miss g.miss 0 0 0])
            test.verifyFalse(any(g.occupied,'all'))
            test.verifyError(@() lab.racing.grid_map(zeros(2,3),a),'lab:GridScan')
            test.verifyError(@() lab.racing.grid_map([0 0 0],a,.5,1,[0 3 0 0]),'lab:GridBounds')
        end

        function oneBeamCannotCertifyWidth(test)
            a = struct('angle',0,'range',3.23);
            g = lab.racing.grid_map([0 0 0],a);
            q = lab.racing.grid_corridor(g,0);
            test.verifyGreaterThan(q.wallM,3)
            test.verifyEqual(q.freeM,0)
            test.verifyEqual(q.travelM,0)
        end

        function incidentAndFirstLap(test)
            r = chapter3_10(false);
            test.verifyEqual(r.summary.beamM,[4.5154;4.5154;3.7561],'AbsTol',1e-4)
            test.verifyEqual(r.summary.freeM,[.7651;.1209;1.7561],'AbsTol',1e-4)
            test.verifyEqual(r.summary.travelM(2),0)
            test.verifyGreaterThan(r.summary.wallM(3),r.summary.freeM(3))
            test.verifyLessThanOrEqual(diff(r.sweep.bestTravelM),1e-12)
            test.verifyEqual(r.sampling.beams,[54;108;216])
            test.verifyEqual(r.sampling.longestRayM,repmat(r.sampling.longestRayM(1),3,1))
            test.verifyGreaterThan(diff(r.sampling.bestStripM),0)
            % Independent SAT overlap check with the Chapter 2 footprint code.
            p = r.p;
            p.cell = r.grid.cell;
            p.width = p.width+2*r.margin;
            [iy,ix] = find(~r.grid.free);
            p.blocks = [r.grid.x(ix)' r.grid.y(iy)'];
            for i = [r.longest r.bestStrip]
                angle = r.options.angle(i);
                for side = [-1 1]
                    p.length = r.options.freeM(i)+side*.0001;
                    rear = [p.lr+p.lidarX 0]+(p.length/2-p.lr)*[cos(angle) sin(angle)];
                    test.verifyEqual(lab.racing.hitWall([rear angle],p),side>0)
                end
            end
        end
    end
end
