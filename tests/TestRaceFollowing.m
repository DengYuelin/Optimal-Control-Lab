classdef TestRaceFollowing < matlab.unittest.TestCase
    % Check what the longitudinal controller can infer before truth scoring.
    methods (TestClassSetup)
        function courseRoot(t)
            t.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))))
        end
    end
    methods (Test)
        function sameDistanceDifferentClosingSpeed(t)
            [road,x,lead] = sample(-14,2.4,2.4);
            [fast,a] = lab.racing.traffic_follow(road,lead,x,[0;0],2.4);
            lead.x(3:4) = lead.x(3:4)/2;
            [slow,b] = lab.racing.traffic_follow(road,lead,x,[0;0],2.4);
            t.verifyEqual(a.gap,b.gap)
            t.verifyEqual(a.reserve,b.reserve)
            t.verifyEqual(b.closing-a.closing,1.2,'AbsTol',1e-5)
            t.verifyEqual(a.gapAfter-b.gapAfter,.096,'AbsTol',1e-5)
            t.verifyLessThan(slow,fast)
        end

        function queuedMotion(t)
            [road,x,lead] = sample(-14,1.4,1.6);
            [~,a] = lab.racing.traffic_follow(road,lead,x,[0;0],2.4);
            [~,b] = lab.racing.traffic_follow(road,lead,x,[3;-3],2.4);
            [~,c] = lab.racing.traffic_follow(road,lead,x,[-3;3],2.4);
            t.verifyEqual(a.queuedM,.192,'AbsTol',1e-12)
            t.verifyEqual([b.queuedV c.queuedV],[2.4 2.4],'AbsTol',1e-12)
            t.verifyEqual(c.reserve-b.reserve,.0096,'AbsTol',1e-12)
            t.verifyEqual(a.stopM,2.4^2/7,'AbsTol',1e-12)
            x(4) = .12;
            [~,d] = lab.racing.traffic_follow(road,lead,x,[-6;-6],2.4);
            t.verifyEqual(d.queuedV,0,'AbsTol',1e-12)
            t.verifyEqual(d.queuedM,.0012,'AbsTol',1e-12)
        end

        function reserveAndFallback(t)
            [road,x,lead] = sample(-14,1.4,1.6);
            [~,a] = lab.racing.traffic_follow(road,lead,x,[0;0],2.4);
            [v,b] = lab.racing.traffic_follow(road,lead,x,zeros(5,1),2.4);
            [~,c] = lab.racing.traffic_follow(road,lead,x,zeros(5,1),2.4,"fixed");
            t.verifyFalse(a.forcedBrake)
            t.verifyLessThan(b.reserve,0)
            t.verifyTrue(b.forcedBrake)
            t.verifyEqual(v,0)
            t.verifyEqual(c.reserve,b.reserve)
            t.verifyFalse(c.forcedBrake)
            lead.P = diag([.25 .25 .1 .1].^2);
            [~,d] = lab.racing.traffic_follow(road,lead,x,[0;0],2.4);
            t.verifyTrue(d.forcedBrake)
            [v,e] = lab.racing.traffic_follow(road,struct('valid',false),x,[],2.4);
            t.verifyEqual(v,0)
            t.verifyTrue(e.forcedBrake && isnan(e.reserve))
        end

        function closedLoop(t)
            a = lab.racing.traffic_run("hard","fixed",2);
            b = lab.racing.traffic_run("hard","guard",2);
            t.verifyEqual(a.status,"contact")
            t.verifyGreaterThan(a.gap(1:end-1),0)
            t.verifyLessThanOrEqual(a.gap(end),0)
            t.verifyLessThan(a.ticks.t(end),a.t(end))
            t.verifyEqual(b.status,"finished")
            t.verifyGreaterThan(min(b.gap),.25)
            t.verifyEqual(b.ticks.appliedAcc,[0;0;b.ticks.acc(1:end-2)])
            t.verifyEqual(a.ticks.gap(1),b.ticks.gap(1),'AbsTol',1e-10)
            t.verifyEqual(a.ticks.reserve(1),b.ticks.reserve(1),'AbsTol',1e-10)
            t.verifyGreaterThan(a.ticks.target(1),b.ticks.target(1))
        end

        function seamAndUnits(t)
            [road,x,lead] = sample(-1,2.4,1.2);
            [v,a] = lab.racing.traffic_follow(road,lead,x,[],2.4);
            t.verifyEqual(a.gap,2.4,'AbsTol',.001)
            t.verifyEqual(v,1.2+1.2*(2.4-.30-.50*2.4),'AbsTol',.002)
            t.verifyEqual(a.reserve,a.gap-.16-.05-2.4^2/7,'AbsTol',1e-10)
        end
    end
end

function [road,x,lead] = sample(s,gap,v)
    road = lab.racing.traffic_road();
    x = [lab.racing.traffic_pose(road,s) 2.4];
    a = lab.racing.traffic_pose(road,s+road.p.lr+road.p.length+gap);
    lead.x = [a(1:2) v*cos(a(3)) v*sin(a(3))]';
    lead.P = diag([.025 .025 .1 .1].^2);
    lead.age = 0;
    lead.valid = true;
end
