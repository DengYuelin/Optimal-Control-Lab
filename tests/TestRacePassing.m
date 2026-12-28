classdef TestRacePassing < matlab.unittest.TestCase
    methods (TestClassSetup)
        function courseRoot(t)
            t.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))))
        end
    end
    methods (Test)
        function bodyAxes(t)
            a = zeros(4,3);
            b = [.51 0 0;0 .19 0;0 .18 0;.12137 .42137 pi/2];
            g = lab.racing.traffic_gap(a,b);
            t.verifyEqual(g,[.10;0;-.01;.24274],'AbsTol',1e-10)
            t.verifyEqual(g,lab.racing.traffic_gap(b,a),'AbsTol',1e-10)
        end

        function mapAndStation(t)
            road = lab.racing.traffic_road();
            u = [-1;-.1;0;.1;1];
            pose = lab.racing.traffic_pose(road,u,.2);
            [s,d] = lab.racing.traffic_project(road,pose(:,1:2));
            t.verifyLessThan(max(abs(mod(s-u+road.L/2,road.L)-road.L/2)),.004)
            t.verifyEqual(d,.2*ones(size(s)),'AbsTol',1e-4)
            [narrow,x,lead] = lab.racing.traffic_scene("narrow",(0:.01:6)');
            t.verifyGreaterThan(min(lab.racing.body_gap(narrow.grid,x(:,1:3))),0)
            t.verifyGreaterThan(min(lab.racing.body_gap(narrow.grid,lead(:,1:3))),0)
            t.verifyEqual(lab.racing.traffic_road().grid.free,road.grid.free)
        end

        function noPassingWithoutEvidence(t)
            [road,x,lead] = lab.racing.traffic_scene("steady",0);
            a.valid = false;
            p = lab.racing.traffic_pass(road,a,x,[0;0],[],"roll");
            t.verifyEqual(p.action,"follow")
            a.valid = true;
            a.age = 0;
            a.P = 1e-4*eye(4);
            h = [cos(lead(3)) sin(lead(3))];
            a.x = [lead(1:2)+road.p.lr*h 2.4*h]';
            p = lab.racing.traffic_pass(road,a,x,[0;0],[],"roll");
            t.verifyEqual(p.action,"follow")
            a.x(3:4) = a.x(3:4)/2;
            p = lab.racing.traffic_pass(road,a,x,[0;0],[],"roll");
            t.verifyEqual(p.action,"pass")
            a.valid = false;
            p = lab.racing.traffic_pass(road,a,x,[0;0],p,"roll");
            t.verifyTrue(p.stop)
            t.verifyEqual(p.action,"abort")
        end

        function sameEvidenceUntilCutIn(t)
            r = chapter3_24(false);
            t.verifyEqual(r.summary.result,["follow";"passed";"passed";"follow";...
                "contact";"abort";"follow";"follow";"follow"])
            c = r.runs{5};
            b = r.runs{6};
            t.verifyEqual(r.runs{3}.X(1:61,:),b.X(1:61,:),'AbsTol',1e-11)
            k = find(b.ticks.action=="abort",1);
            t.verifyGreaterThan(b.ticks.t(k),.6)
            t.verifyLessThan(b.ticks.t(k),c.t(end))
            t.verifyEqual(b.X(1:4*k-3,:),c.X(1:4*k-3,:),'AbsTol',1e-10)
            t.verifyLessThanOrEqual(b.ticks.passGap(k),0)
            t.verifyGreaterThan(b.ticks.exitGap(k),0)
            t.verifyGreaterThan(min(b.gap),0)
            t.verifyLessThanOrEqual(c.gap(end),0)
            t.verifyGreaterThan(min(c.gap(1:end-1)),0)
            t.verifyLessThan(r.runs{9}.ticks.wallGap(1),0)
            t.verifyTrue(all(r.runs{9}.ticks.action=="follow"))
            t.verifyTrue(isfinite(r.summary.mergeOKS(3)))
            t.verifyGreaterThan(r.summary.aheadM(3),.41)
            t.verifyLessThan(abs(r.runs{3}.d(end)),.1)
            fig = lab.racing.replay_traffic(c,b,.8,'off');
            t.addTeardown(@delete,fig)
            clock = findall(fig,'Tag','TrafficTime');
            t.verifyNumElements(clock,1)
            fig.WindowKeyPressFcn(fig,struct('Key','rightarrow'))
            t.verifyEqual(clock.Value,.84,'AbsTol',1e-10)
            fig.WindowKeyPressFcn(fig,struct('Key','end'))
            t.verifyEqual(clock.Value,6)
            t.verifyError(@() lab.racing.replay_traffic(c,r.runs{3},0,'off'),'lab:TrafficPair')
        end

        function iniReplay(t)
            [s,runs] = lab.racing.traffic_ini();
            t.verifyLessThan(max(s.replayMax),1e-6)
            t.verifyEqual(s.result,["reverse";"finished";"finished";"contact";"finished";"finished"])
            t.verifyLessThan(runs{1}.X(end,4),0)
            t.verifyEqual(s.action(3:6),["clear";"pass";"abort";"follow"])
            t.verifyLessThan(s.abortS(5),s.endS(4))
            t.verifyGreaterThan(min(s.gapM([2 3 5 6])),0)
        end
    end
end
