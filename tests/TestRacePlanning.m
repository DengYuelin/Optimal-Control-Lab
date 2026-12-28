classdef TestRacePlanning < matlab.unittest.TestCase
    % Metric handoff, feedforward alignment and closed-loop acceptance.
    methods (TestClassSetup)
        function courseRoot(test)
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))))
        end
    end
    methods (Test)
        function footprintAndOutside(test)
            g = struct('cell',.05,'origin',[0 0],'free',true(40,40));
            g.free(:,31) = false;
            x = [1 1 0;1.3 1 0;1.3 1 pi/2;-.5 1 0];
            a = lab.racing.body_gap(g,x,0);
            test.verifyEqual(a(1:3),[.17363;-.095;.105],'AbsTol',1e-10)
            test.verifyLessThan(a(4),0)
            test.verifyEqual(a<=0,lab.racing.body_gap(g,x,0,0)<=0)
            test.verifyEqual(lab.racing.body_gap(g,x(1,:),.08),.09363,'AbsTol',1e-10)
            p = lab.racing.sim1_parameters();
            p.cell = g.cell;
            p.blocks = [1.525*ones(40,1) (.025:.05:1.975)'];
            z = [1.25*ones(50,1) ones(50,1) linspace(0,2*pi,50)'];
            hit = arrayfun(@(k) lab.racing.hitWall(z(k,:),p),(1:50)');
            test.verifyEqual(lab.racing.body_gap(g,z,0)<=0,hit)
        end

        function threeLinesSameSpeed(test)
            r = chapter3_16(false);
            test.verifyTrue(all(r.summary.status=="finished"))
            test.verifyLessThan(r.summary.lengthM(2),r.summary.lengthM(1))
            test.verifyLessThan(r.summary.peakKappa(3),r.summary.peakKappa(1))
            test.verifyLessThan(r.lines.residual,.001)
            test.verifyTrue(all(r.lines.offset<=r.lines.bounds(:,1) & ...
                r.lines.offset>=-r.lines.bounds(:,2),'all'))
            test.verifyGreaterThan(min(r.summary.gapM),0)
            test.verifyEqual(r.summary.sat,[0;43;0])
            test.verifyLessThan(max(r.replayMax),1e-6)
            for k = 1:3
                test.verifyTrue(all(r.ini{k}.ticks.ref==1.6))
                test.verifyTrue(all(isfinite(r.estimate{k}.ticks.steer)))
                test.verifyEqual(r.estimate{k}.ticks.t(end)+.04,r.estimate{k}.t(end),'AbsTol',1e-9)
            end
        end

        function handoffAndCadence(test)
            r = chapter3_18(false);
            test.verifyEqual(r.rejections.reason,["ok";"version";"version";"expired";...
                "direction";"station";"seam";"width";"steering";"speed";"invalid"])
            test.verifyGreaterThan(r.summary.peakRad(1),.35)
            test.verifyLessThan(r.summary.peakRad(2),.01)
            test.verifyGreaterThan(r.seamError,.1)
            test.verifyEqual(r.wrap(r.offset==0,2:end),r.packet.rows(1,2:end),'AbsTol',1e-9)
            p = r.packet;
            p.mapId = 8; p.version = 2; p.issued = 1; p.until = 3;
            test.verifyError(@() lab.racing.route_tracker(p),'lab:RejectedPlan')
            t = lab.racing.route_tracker(p,false,1.5,8,2);
            test.verifyEqual(t.until,1.5)
            test.verifyEqual(lab.racing.route_check(p,3,8,2),"expired")
            p.rows(:,8) = .1;
            test.verifyEqual(lab.racing.route_check(p,2,8,2),"offset")
        end

        function openPathAndLimits(test)
            g = struct('cell',.05,'origin',[0 0],'free',true(40,40));
            x = [.2 1;.3 1;.6 1;1.2 1];
            p = lab.racing.route_packet(x,g,false,1.6);
            test.verifyEqual(p.rows(:,1),[0;.1;.4;1],'AbsTol',1e-12)
            test.verifyEqual(p.rows(:,6:7),ones(4,2),'AbsTol',1e-12)
            test.verifyEqual(lab.racing.route_check(p),"ok")
            test.verifyError(@() lab.racing.route_packet([x;x(1,:)],g,true,1.6),'lab:RouteStep')
            p.rows(2,10) = .3;
            test.verifyEqual(lab.racing.route_check(p),"speed")
            p.rows(2,11) = .8;
            test.verifyError(@() lab.racing.route_tracker(p),'lab:RejectedPlan')
        end

        function bothSearchesOneInterface(test)
            r = chapter3_20(false);
            test.assertEqual(height(r.summary),6)
            test.verifyEqual(r.search.status,["found";"found";"exhausted";"exhausted"])
            test.verifyEqual(r.geometry.reason,["steering";"ok";"ok";"ok"])
            test.verifyEqual(r.summary.result,["rejoined";"rejoined";"rejoined";"rejoined";"missed";"missed"])
            test.verifyGreaterThan(min(r.summary.gapM),0)
            test.verifyLessThan(r.summary.endCm(6),10)
            test.verifyGreaterThan(r.summary.endDeg(6),10)
            test.verifyLessThan(max(r.replayMax),1e-6)
            test.verifyEqual(r.ablation.result(1),"rejoined")
            test.verifyGreaterThan(r.ablation.peakCm(3),r.ablation.peakCm(2))
            for k = 1:6
                a = r.ini{k}.ticks;
                test.verifyEqual(a.sent,[0;a.steer(1:end-1)],'AbsTol',1e-8)
                test.verifyEqual(a.v(1),1.6,'AbsTol',1e-8)
                test.verifyEqual(lab.racing.route_check(r.packets{k}),"ok")
            end
        end
    end
end
