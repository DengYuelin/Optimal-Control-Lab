classdef TestRaceSlam < matlab.unittest.TestCase
    % Prefix consistency, failed matches and an independent placement check.
    methods (TestClassSetup)
        function courseRoot(test)
            root = fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(root))
        end
    end
    methods (Test)
        function futureScansDoNotRewritePoses(test)
            [z,s] = shortTape(110);
            a = lab.racing.slam_frontend(z,s);
            [z,s] = shortTape(70);
            b = lab.racing.slam_frontend(z,s);
            test.verifyEqual(b.pose,a.pose(1:70,:),'AbsTol',1e-11)
            test.verifyEqual(b.key,a.key(a.key<=70))
            test.verifyEqual(a.pose(1,:),[0 0 0])
            for k = 2:numel(a.t)
                past = a.key(a.key<k);
                test.verifyEqual(a.anchor(k),past(end))
                test.verifyEqual(a.oldest(k),past(max(1,end-a.keep+1)))
            end
        end

        function rejectedScanSkipsInsertion(test)
            [z,s] = shortTape(75);
            normal = lab.racing.slam_frontend(z,s);
            k = normal.key(2);
            s.range(k,:) = NaN;
            dropout = lab.racing.slam_frontend(z,s);
            test.verifyFalse(dropout.accepted(k))
            test.verifyEqual(dropout.pose(k,:),dropout.prediction(k,:))
            test.verifyFalse(any(dropout.key==k))
            test.verifyEqual(dropout.anchor(k+1),1)
            test.verifyEqual(dropout.pose(1:k-1,:),normal.pose(1:k-1,:))
            s.range(1,:) = NaN;
            test.verifyError(@() lab.racing.slam_frontend(z,s),'lab:SlamStart')
        end

        function injectedBiasAndClocks(test)
            [z,s] = shortTape(40);
            a = lab.racing.slam_frontend(z,s);
            clean = lab.racing.slam_frontend(z,s,0);
            test.verifyEqual(a.odom(:,3)-clean.odom(:,3),a.t*.01,'AbsTol',1e-12)
            s.t(10) = s.t(10)+.01;
            test.verifyError(@() lab.racing.slam_frontend(z,s),'lab:SlamClock')
        end

        function scoreMapAndRevisit(test)
            r = chapter3_12(false);
            test.verifyEqual(numel(r.key),420)
            test.verifyEqual(size(r.pose),[1701 3])
            test.verifyEqual(r.revisit.frame,1177)
            test.verifyEqual(r.revisit.time,47.04,'AbsTol',1e-10)
            test.verifyEqual(r.summary.positionCm,[326.94;38.337],'AbsTol',.01)
            test.verifyEqual(r.summary.endpointCm,[341.62;40.058],'AbsTol',.01)
            test.verifyGreaterThan(nnz(r.map.occupied),1000)
            test.verifyFalse(any(r.map.free & r.map.occupied,'all'))
            for i = 1:2
                diffXY = vertcat(r.rays{:,i})-vertcat(r.rays{:,3});
                test.verifyEqual(size(diffXY,1),r.endpointCount)
                test.verifyEqual(100*sqrt(mean(sum(diffXY.^2,2))),r.summary.endpointCm(i),'AbsTol',1e-9)
            end
        end
    end
end

function [z,s] = shortTape(n)
    [z,s] = lab.racing.explore_log();
    z = z(1:1+4*(n-1),:);
    z.deltaApplied(end) = NaN;
    s.t = s.t(1:n);
    s.range = s.range(1:n,:);
end
