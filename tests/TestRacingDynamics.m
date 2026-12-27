classdef TestRacingDynamics < matlab.unittest.TestCase
    % Independent sign, timing and regression checks for lesson 2.3.
    properties
        p
        q
    end
    methods (TestClassSetup)
        function prepare(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            t.p = lab.racing.scenario();
            t.q = lab.racing.tire_params(t.p);
        end
    end
    methods (Test)
        function geometryAndAxleLoads(t)
            q = t.q;
            t.verifyEqual(q.lf+q.lr,t.p.L,AbsTol=1e-14)
            t.verifyEqual(sum(q.Fz),9.81*q.m,AbsTol=1e-12)
            t.verifyEqual(q.lf*q.Fz(1),q.lr*q.Fz(2),AbsTol=1e-12)
            r = 2.4*tan(.15)/t.p.L;
            [~,~,slip,force] = lab.racing.lateral_step([q.lr*r r],2.4,.15,q,"linear");
            t.verifyEqual(slip,[0 0],AbsTol=1e-12)
            t.verifyEqual(force,[0 0],AbsTol=1e-12)
        end

        function reversalCannotInstantlyChangeYaw(t)
            q = t.q;
            d = .1;
            a = lab.racing.predict_lateral([2.4;2.4],[d;-d],q,"linear");
            front = q.C(1)*d*cos(d);
            t.verifyEqual(a.yawRate,[0;q.dt*q.lf*front/q.Iz],AbsTol=1e-12)
            t.verifyEqual(a.vy,[0;q.dt*front/q.m],AbsTol=1e-12)
        end

        function saturationAndSymmetry(t)
            q = t.q;
            [z,~,~,f] = lab.racing.lateral_step([1 -2],2,-.4,q,"bounded");
            [neg,~,~,g] = lab.racing.lateral_step([-1 2],2,.4,q,"bounded");
            t.verifyLessThanOrEqual(abs(f),q.limit)
            t.verifyEqual(g,-f,AbsTol=1e-12)
            t.verifyEqual(neg,-z,AbsTol=1e-12)
            [~,~,~,small] = lab.racing.lateral_step([0 0],2,1e-7,q,"bounded");
            t.verifyEqual(small(1)/1e-7,q.C(1),RelTol=1e-10)
        end

        function rearAxleAndStandstill(t)
            p = t.p;
            q = t.q;
            x = [0 0 0 2];
            next = lab.racing.dynamic_step(x,[.3 0],[0 0],p,q,"linear");
            t.verifyEqual(next,[.02 .003 0 2],AbsTol=1e-12)
            turn = q.dt;
            next = lab.racing.dynamic_step(x,[q.lr 1],[0 0],p,q,"linear");
            t.verifyEqual(next,[2*sin(turn) 2*(1-cos(turn)) turn 2],AbsTol=1e-12)
            [next,z] = lab.racing.dynamic_step(p.x0,[1 2],[.2 0],p,q,"bounded");
            t.verifyEqual(next,p.x0)
            t.verifyEqual(z,[0 0])
        end

        function recordedInputsAndClosedLoop(t)
            [r,f] = chapter2_03('off');
            t.addTeardown(@() close(f))
            t.verifyEqual(r.yaw.steps,[398;399;232;222])
            t.verifyEqual(r.yaw.kinematic,[.000046616;.000023369;.43704;.40205],AbsTol=5e-6)
            t.verifyEqual(r.yaw.linear,[.019271;.010064;.100106;.092636],AbsTol=5e-6)
            t.verifyLessThan(max(r.pulses.cppMaxDiff),1e-9)
            t.verifyLessThan(r.tests(4).kinematic.yawRate(51),0)
            t.verifyGreaterThan(r.tests(4).data.yawRate(51),0)
            t.verifyGreaterThan(r.tests(4).linear.yawRate(51),0)
            t.verifyEqual(r.runs(2).kinematic.status,"finished")
            t.verifyEqual(r.runs(2).linear.status,"timeout")
            t.verifyEqual(r.runs(2).ini.status,"finished")
            t.verifyEqual(height(r.closed),16)
        end
    end
end
