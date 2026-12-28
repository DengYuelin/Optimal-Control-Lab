classdef TestRaceBaseline < matlab.unittest.TestCase
    % Topology, seam, independent map inputs and rectangular clearance.
    methods (TestClassSetup)
        function courseRoot(test)
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))))
        end
    end
    methods (Test)
        function disconnectedCornersAndHoles(test)
            m = false(12,12);
            m(2:8,2:8) = true;
            m(4:6,4:6) = false;
            m(9:10,9:10) = true; % touches the larger region only at a corner
            g = struct('free',m,'cell',1,'origin',[0 0]);
            [component,holes] = lab.racing.track_region(g,[1.5 1.5],0);
            test.verifyEqual(holes,1)
            test.verifyEqual(nnz(component),40)
            test.verifyFalse(component(9,9))
            test.verifyError(@() lab.racing.track_region(g,[1.5 1.5],1.1),'lab:LoopStart')
            g.free(2:3,5) = false;
            [~,holes] = lab.racing.track_region(g,[1.5 1.5],0);
            test.verifyEqual(holes,0)
        end

        function brokenSkeletonAndUnknownCell(test)
            g = struct('free',true(10),'origin',[0 0],'cell',1);
            skeleton = false(10);
            skeleton(5,2:9) = true;
            test.verifyError(@() lab.racing.track_loop(g,[2 5],0,skeleton),'lab:LoopShape')
            g.free(5,5) = false;
            test.verifyError(@() lab.racing.track_loop(g,[2 5],0,skeleton),'lab:Skeleton')
        end

        function skeletonReplayAndSingleCycle(test)
            a = lab.racing.learned_track("bundled");
            b = lab.racing.learned_track();
            test.verifyEqual(a.geom,b.geom,'AbsTol',1e-10)
            test.verifyEqual(a.cycle,b.cycle)
            test.verifyTrue(all(a.skeleton(a.cycle)))
            test.verifyTrue(all(a.grid.free(a.region)))
            test.verifyTrue(all(a.region(a.skeleton)))
            test.verifyLessThan(nnz(a.cycle),nnz(a.skeleton))
            test.verifyEqual(a.time,47,'AbsTol',1e-8)
            test.verifyEqual(size(a.key,1),290)
            test.verifyEqual(a.holes,1)
        end

        function originalGeometryUnchanged(test)
            root = fileparts(fileparts(mfilename('fullpath')));
            reference = readmatrix(fullfile(root,'data','RCA2','advanced','map.csv'));
            test.verifyEqual(lab.racing.lap_map(),reference,'AbsTol',1e-7)
        end

        function seamAndBodyCheck(test)
            r = chapter3_15(false);
            test.verifyEqual(r.regions.holes,[29;4;2;1;0])
            test.verifyEqual(r.summary.source,["original";"learned"])
            test.verifyEqual(r.summary.lengthM,[97.846;100.38],'AbsTol',.02)
            test.verifyLessThan(max(abs(r.summary.turnDeg)),.2)
            test.verifyEqual(r.summary.seamCm,[10;10],'AbsTol',.01)
            test.verifyGreaterThan(min(r.learned.geom(:,3:4),[],'all'),.35)
            test.verifyGreaterThan(r.learned.geom(2,1),r.learned.geom(1,1))
            test.verifyEqual(r.learned.pose(1:5:end,1:2),r.learned.geom(:,1:2),'AbsTol',1e-12)
            test.verifyEqual(r.summary.gapCm,[33.79;45.03],'AbsTol',.10)
            test.verifyTrue(all(diff(r.sweep.learnedCm)<0))
            test.verifyEqual(r.sweep.learnedHits(2),0)
            test.verifyGreaterThan(r.sweep.learnedHits(end),0)
        end
    end
end
