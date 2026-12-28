classdef TestRaceTrafficTrack < matlab.unittest.TestCase
    % Test the boundary between simulated returns, candidate detections and tracks.
    properties
        road
    end
    methods (TestClassSetup)
        function courseRoot(test)
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))))
            test.road = lab.racing.traffic_road();
        end
    end
    methods (Test)
        function sensorOriginAndFirstHit(test)
            road = test.road;
            ego = lab.racing.traffic_pose(road,-10);
            front = ego+[3*cos(ego(3)) 3*sin(ego(3)) 0];
            before = lab.racing.traffic_scan(road,ego,[]);
            scan = lab.racing.traffic_scan(road,ego,front);
            test.verifyEqual(sort(fieldnames(scan)),{'angle';'range'})
            test.verifySize(scan.range,[1 1080])
            test.verifyLessThanOrEqual(scan.range,before.range)
            p = lab.racing.sim1_parameters();
            expected = 3-p.lidarX-p.length/2;
            test.verifyEqual(scan.range(540)*cos(scan.angle(540)),expected,'AbsTol',1e-10)
            [t,o] = lab.racing.traffic_track(road,ego,scan,[],.04);
            test.verifyFalse(t.valid)
            test.verifyEqual(o.match,1)
            centre = front(1:2)+p.lr*[cos(front(3)) sin(front(3))];
            test.verifyLessThan(norm(t.x(1:2)'-centre),.015)
            % The learner receives no information about a car behind a wall.
            bend = lab.racing.traffic_pose(road,31);
            nextLane = lab.racing.traffic_pose(road,38);
            base = lab.racing.traffic_scan(road,bend,[]);
            hidden = lab.racing.traffic_scan(road,bend,nextLane);
            test.verifyEqual(hidden,base)
        end

        function movingSensorAndLostTrack(test)
            road = test.road;
            leader = lab.racing.traffic_pose(road,-10);
            t = [];
            for k = 1:20
                ego = lab.racing.traffic_pose(road,-13+.04*(k-1));
                scan = lab.racing.traffic_scan(road,ego,leader);
                t = lab.racing.traffic_track(road,ego,scan,t,.04);
                test.verifyEqual(t.valid,k>=3)
                test.verifyEqual(t.age,0)
                test.verifyGreaterThan(min(eig(t.P)),0)
            end
            test.verifyLessThan(norm(t.x(3:4)),.05)
            % A different target outside the gate cannot teleport the track.
            other = lab.racing.traffic_pose(road,-8);
            foreign = lab.racing.traffic_scan(road,ego,other);
            [coast,obs] = lab.racing.traffic_track(road,ego,foreign,t,.04);
            test.verifyNotEmpty(obs.centres)
            test.verifyEqual(obs.match,0)
            test.verifyTrue(coast.valid)
            test.verifyEqual(coast.age,.04)
            scan.range(:) = NaN;
            for j = 1:10
                old = trace(t.P);
                t = lab.racing.traffic_track(road,ego,scan,t,.04);
                test.verifyTrue(t.valid)
                test.verifyEqual(t.age,.04*j,'AbsTol',1e-12)
                test.verifyGreaterThan(trace(t.P),old)
            end
            t = lab.racing.traffic_track(road,ego,scan,t,.04);
            test.verifyFalse(t.valid)
            test.verifyEqual(t.hits,0)
        end

        function comparisonIncludesFailures(test)
            r = chapter3_21(false);
            s = r.summary;
            test.verifyEqual(s.fpOne(1:2),[0;2])
            test.verifyEqual(s.fpKF(1:2),[0;0])
            test.verifyGreaterThan(s.fpKF(3),0)
            test.verifyEqual(s.missOne(4:6),[0;0;5])
            test.verifyEqual(s.missKF(4:6),[2;2;2])
            test.verifyLessThan(s.rmsKF(4:6),s.rmsOne(4:6))
            test.verifyTrue(all(isnan(r.trials(6).one(26:30,:)),'all'))
            test.verifyEqual(r.trials(6).age(26:31),[.04;.08;.12;.16;.20;0],'AbsTol',1e-12)
        end
    end
end
