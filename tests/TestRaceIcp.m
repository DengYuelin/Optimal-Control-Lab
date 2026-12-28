classdef TestRaceIcp < matlab.unittest.TestCase
    % Point-to-line measurements, local degeneracy and 2.20 incident scores.
    methods (TestClassSetup)
        function courseRoot(test)
            root = fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(root))
        end
    end
    methods (Test)
        function twoParallelWallsCannotLocateForwardMotion(test)
            p = lab.racing.sim1_parameters();
            forward = repmat((0:.06:2)',2,1);
            left = repelem([1;-1],numel(forward)/2);
            arm = forward-p.lr-p.lidarX;
            angle = atan2(left,arm);
            rho = hypot(left,arm);
            walls = lab.racing.icp_map(angle,rho);
            [x,info] = lab.racing.icp_match(walls,[.07 .10 .025],angle,rho);
            test.verifyTrue(info.ok)
            test.verifyEqual(x,[.07 0 0],'AbsTol',1e-5)
            test.verifyLessThan(info.ratio,1e-12)
            test.verifyLessThan(info.rms,1e-5)
        end

        function insufficientPairsKeepPrediction(test)
            target = lab.racing.icp_map();
            seed = [5 3 1];
            [x,info] = lab.racing.icp_match(target,seed,zeros(20,1),...
                [ones(11,1);0;NaN;Inf;30*ones(6,1)]);
            test.verifyFalse(info.ok)
            test.verifyEqual(x,seed)
            test.verifyError(@() lab.racing.icp_match(target,seed,1,ones(2,1)),'lab:Scan')
        end

        function localStepUsesEarlierHeading(test)
            [z,~,scan] = lab.racing.lidar_log();
            step = lab.racing.icp_motion(z);
            test.verifySize(step,[435 3])
            test.verifySize(scan.range,[436 108])
            path = lab.racing.dead_reckoning(z);
            angle = path.gyro(1:4:end-1,3);
            c = cos(angle);
            s = sin(angle);
            xy = [step(:,1).*c-step(:,2).*s step(:,1).*s+step(:,2).*c];
            test.verifyEqual(cumsum([xy step(:,3)]),path.gyro(5:4:end,:),'AbsTol',1e-11)
        end

        function alignASingleBend(test)
            [~,truth,scan] = lab.racing.lidar_log();
            map = lab.racing.icp_map();
            k = find(abs(scan.t-10.8)<1e-8);
            reference = truth{4*(k-1)+1,["xR","yR","psi"]};
            seed = reference+[.08 .05 .03];
            [x,info] = lab.racing.icp_match(map,seed,scan.angle,scan.range(k,:)');
            test.verifyTrue(info.ok)
            test.verifyGreaterThan(info.ratio,.5)
            test.verifyLessThan(norm(x(1:2)-reference(1:2)),.04)
            test.verifyLessThan(abs(x(3)-reference(3)),.015)
        end

        function incidentAndRangeAblation(test)
            r = chapter3_08(false);
            test.verifyEqual(r.summary.positionCm,[41.18;43.79;2.12],'AbsTol',.1)
            test.verifyTrue(all(r.accepted,'all'))
            test.verifyGreaterThan(r.compare.ratio(2),3*r.compare.ratio(1))
            test.verifyLessThan(r.probe.ratio(1),.01)
            test.verifyGreaterThan(r.probe.forwardCm(1),30)
            test.verifyLessThan(r.probe.fitCm(1),3)
            test.verifyLessThan(abs(r.probe.forwardCm(2)),3)
        end
    end
end
