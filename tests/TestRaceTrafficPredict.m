classdef TestRaceTrafficPredict < matlab.unittest.TestCase
    % Check time propagation, coordinate conventions and matched comparisons.
    methods (TestClassSetup)
        function courseRoot(t)
            t.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))))
        end
    end
    methods (Test)
        function planarPropagation(t)
            [road,a] = seed(91,.1);
            a.x(3:4) = [1.7;.2];
            % Include position-velocity cross terms and anisotropic noise.
            G = [.1 0 0 0;.03 .09 0 0;.25 .11 .01 0;0 .20 .1 .06];
            a.P = G*G';
            h = [0 .4 1.2];
            z = lab.racing.traffic_predict(road,a,h,'cv');
            t.verifyEqual(z.pose(:,1:2),a.x(1:2)'+h'*a.x(3:4)','AbsTol',1e-12)
            for i = 1:numel(h)
                F = [eye(2) h(i)*eye(2)];
                R = [cos(z.yaw(i)) -sin(z.yaw(i));sin(z.yaw(i)) cos(z.yaw(i))];
                v = diag(R'*F*a.P*F'*R)+([.14;.07]*h(i)^2/2).^2;
                t.verifyEqual([z.sigmaS(i);z.sigmaD(i)],sqrt(v),'AbsTol',1e-12)
            end
        end

        function crossingTheSeam(t)
            [road,a] = seed(-.2,0);
            z = lab.racing.traffic_predict(road,a,[0 .2 .8]);
            t.verifyEqual(z.s,road.L-.2+1.6*z.t,'AbsTol',1e-9)
            t.verifyEqual(z.pose(:,1:2),lab.racing.traffic_pose(road,z.s)*eye(3,2),'AbsTol',1e-9)
            cv = lab.racing.traffic_predict(road,a,[0 .2 .8],"cv");
            t.verifyGreaterThan(cv.s(2),road.L)
            t.verifyLessThan(abs(cv.s(2)-cv.s(1)),.4)
        end

        function carryLateralVelocity(t)
            [road,a] = seed(90,0);
            q = lab.racing.traffic_pose(road,90);
            a.x(3:4) = a.x(3:4)+.4*[-sin(q(3));cos(q(3))];
            z = lab.racing.traffic_predict(road,a,[0 .2 .6 2]);
            t.verifyEqual(z.d,.4*.45*(1-exp(-z.t/.45)),'AbsTol',1e-10)
            t.verifyGreaterThan(diff(z.d),0)
            t.verifyLessThan(z.d(end),.18)
            t.verifyEqual(z.pose(1,1:2),a.x(1:2)')
        end

        function stationaryTargetAndAge(t)
            [road,a] = seed(91,0);
            a.x(3:4) = 0;
            z = lab.racing.traffic_predict(road,a,[0 .4 1]);
            t.verifyEqual(z.pose,repmat(z.pose(1,:),3,1),'AbsTol',1e-10)
            t.verifyEqual(z.halfS,.41/2+2*z.sigmaS,'AbsTol',1e-12)
            t.verifyEqual(z.halfD,.19/2+2*z.sigmaD,'AbsTol',1e-12)
            a.age = .24;
            y = lab.racing.traffic_predict(road,a,1);
            t.verifyGreaterThan(y.sigmaS,z.sigmaS(end))
            t.verifyGreaterThan(y.sigmaD,z.sigmaD(end))
            a.valid = false;
            t.verifyError(@() lab.racing.traffic_predict(road,a,0),'lab:TrafficTrack')
        end

        function dropoutIsPaired(t)
            r = chapter3_22(false);
            a = r.results;
            t.verifySize(a,[4 2])
            t.verifySize(a(1,1).covered,[36 21])
            for m = 1:2
                t.verifyEqual([a(2,m).tracks.age],zeros(1,21))
                t.verifyEqual([a(3,m).tracks.age],repmat(.24,1,21),'AbsTol',1e-12)
                t.verifyEqual(a(3,m).distance,a(4,m).distance)
                t.verifyGreaterThan(a(3,m).areaM2,a(4,m).areaM2)
                t.verifyEqual(a(2,m).truth,a(3,m).truth)
            end
            t.verifyEqual(a(2,1).tracks,a(2,2).tracks)
            t.verifyLessThan(a(2,2).errorM(26),a(2,1).errorM(26))
            t.verifyGreaterThan(a(2,2).coverage(26),a(2,1).coverage(26))
            t.verifyGreaterThan(a(3,2).coverage(26),a(4,2).coverage(26))
        end
    end
end

function [road,a] = seed(s,d)
    road = lab.racing.traffic_road();
    q = lab.racing.traffic_pose(road,s,d);
    a.valid = true;
    a.x = [q(1);q(2);1.6*cos(q(3));1.6*sin(q(3))];
    a.P = diag([.02 .02 .20 .20].^2);
    a.age = 0;
end
