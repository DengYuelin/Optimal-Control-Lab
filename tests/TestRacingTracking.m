classdef TestRacingTracking < matlab.unittest.TestCase
    properties
        p
        low
        high
    end
    methods (TestClassSetup)
        function prepare(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            t.p = lab.racing.scenario();
            t.low = lab.racing.tracking_design(t.p,1.2);
            t.high = lab.racing.tracking_design(t.p,2.4);
        end
    end

    methods (Test)
        function sharedVertexAndWrappedAngles(t)
            p = t.p;
            % The projection of a recorded sample can pick either segment.
            j = 167;
            s = p.s(j);
            a = lab.racing.heading_error(s,1,p,j-1);
            b = lab.racing.heading_error(s,1,p,j);
            t.verifyEqual(a,b,AbsTol=1e-13)
            p.midS = [0;1];
            p.midYaw = unwrap(deg2rad([179;-179]));
            t.verifyEqual(lab.racing.heading_error(.5,-pi,p,1),0,AbsTol=1e-12)
            t.verifyEqual(lab.racing.heading_error(2,-pi,p,2),deg2rad(-1),AbsTol=1e-12)
        end

        function sampledStraightModel(t)
            % Independent central differences of the nonlinear bicycle
            % with the actual wheel applied before each servo update.
            p = t.p;
            v = 2.4;
            D = eye(4)*1e-6;
            J = zeros(3,4);
            for i = 1:4
                J(:,i) = (tick(D(i,:))-tick(-D(i,:)))'/(2e-6);
            end
            [A,B] = lab.racing.path_linearization(p,v,0);
            t.verifyEqual([A B],J,AbsTol=1e-8)
            t.verifyLessThan(max(abs(eig(A-B*t.high.K))),1)

            function z = tick(y)
                x = [0 y(1) y(2) v];
                wheel = y(3);
                for k = 1:round(p.Ts/p.dt)
                    x = lab.racing.bicycle(x,[wheel 0],p);
                    wheel = lab.racing.steer_step(wheel,y(4),p,"servo");
                end
                z = [x(2:3) wheel];
            end
        end

        function trimAndAblations(t)
            d = t.high;
            t.verifyEqual(t.low.feed,t.low.speed)
            t.verifyEqual(d.feed(:,1:3),d.tv(:,1:3))
            t.verifyEqual(d.speed(:,1:3),d.tv(:,1:3))
            t.verifyEqual(d.feed(:,4:6),d.fixed(:,4:6))
            t.verifyGreaterThan(range(d.tv(:,4)),.1)
            t.verifyGreaterThan(norm(d.K0-d.K),.1)
            a = (1-21.21*t.p.dt)^round(t.p.Ts/t.p.dt);
            next = a*d.tv(1:end-1,2)+(1-a)*d.tv(1:end-1,3);
            t.verifyEqual(next,d.tv(2:end,2),AbsTol=1e-12)
            t.verifyEqual(d.tv(:,2),atan(t.p.L*d.kappa),AbsTol=1e-12)
        end

        function feedbackAndClipping(t)
            p = t.p;
            d = t.low;
            u = lab.racing.track_step(d.fixed,p.s0,0,deg2rad(5),0,p);
            t.verifyEqual(u,-deg2rad(5)*d.K0(2),AbsTol=1e-12)
            t.verifyEqual(lab.racing.track_step(d.fixed,p.s0,1,0,0,p),p.steer(1))
            t.verifyEqual(lab.racing.track_step(d.fixed,p.s0,-1,0,0,p),p.steer(2))
            j = 117;
            row = mean(d.tv(j:j+1,:),1);
            actual = lab.racing.track_step(d.tv,row(1),0,0,row(2),p);
            t.verifyEqual(actual,row(3),AbsTol=1e-12)
        end

        function bundledRuns(t)
            [r,f] = chapter2_04('off');
            t.addTeardown(@() close(f))
            t.verifyEqual(height(r.summary),30)
            z = [0;deg2rad(3);0];
            t.verifyEqual(r.straight.total(2),z'*r.design(2).P*z,AbsTol=1e-10)
            t.verifyLessThan(r.straight.total(2),r.straight.total(1))
            t.verifyGreaterThan(r.straight.lateral(2),r.straight.lateral(1))
            pid = r.ini.mode=="pid";
            t.verifyTrue(all(isnan(r.ini.rmsCm(pid))))
            t.verifyTrue(all(r.ini.status(pid)=="contact"))
            t.verifyTrue(all(r.ini.status(~pid)=="finished"))
            t.verifyEqual(sum(r.ini.ticks(~pid)),2700)
            t.verifyEqual(r.ini.rmsCm(~pid),...
                [4.8963;.20062;.20062;.20581;6.9269;2.2326;2.5174;2.6224],AbsTol=1e-4)
            [f2,rgb] = lab.racing.replay(r.feedforward(2),'off','',3.2);
            t.addTeardown(@() close(f2))
            t.verifyNotEmpty(rgb)
        end
    end
end
