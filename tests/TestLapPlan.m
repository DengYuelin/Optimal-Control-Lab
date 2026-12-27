classdef TestLapPlan < matlab.unittest.TestCase
    % Full-lap geometry, curvature and speed constraints, including the seam.
    properties
        map
        plan
        line
    end
    methods (TestClassSetup)
        function prepare(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            t.map = lab.racing.lap_map();
            [t.plan,t.line] = lab.racing.lap_plan(t.map,.75);
        end
    end
    methods (Test)
        function mapGeometry(t)
            xy = t.map(:,1:2);
            edges = circshift(xy,-1)-xy;
            ds = vecnorm(edges,2,2);
            t.verifyGreaterThan(sum(ds),95)
            t.verifyLessThan(sum(ds),100)
            t.verifyLessThan(max(abs(ds-.10)),.001)
            t.verifyLessThan(norm(xy(1,:)-[-14.878229 8.393228]),1.1)
            t.verifyGreaterThan(dot(edges(1,:)/ds(1),[cos(-3.067317) sin(-3.067317)]),.99)
            t.verifyGreaterThan(min(t.map(:,3:4),[],'all'),.35)
        end

        function offsetsAndCurvature(t)
            xy = t.map(:,1:2);
            edge = circshift(xy,-1)-xy;
            theta = atan2(edge(:,2),edge(:,1));
            dtheta = theta-circshift(theta,1);
            ds = vecnorm(edge,2,2);
            centre = atan2(sin(dtheta),cos(dtheta))./(.5*(ds+circshift(ds,1)));
            t.verifyLessThan(max(abs(t.plan(:,3))),max(abs(centre)))
            t.verifyLessThan(mean(t.plan(:,3).^2),mean(centre.^2))
            t.verifyLessThanOrEqual(max(t.plan(:,1)-t.map(:,3)), -.35+1e-12)
            t.verifyLessThanOrEqual(max(-t.plan(:,1)-t.map(:,4)), -.35+1e-12)
            % Check absolute clearance independently of normal-ray widths.
            root = fileparts(fileparts(mfilename('fullpath')));
            raw = flipud(imread(fullfile(root,'data','RCA2','RCA2.png')));
            wall = double(raw(:,:,1))<=.35*double(max(raw(:)));
            distance = bwdist(wall)*.05;
            uv = (t.line-[-24.252060 -8.117816])/.05+.5;
            t.verifyGreaterThan(min(interp2(distance,uv(:,1),uv(:,2))),.5)
        end

        function allGripLimits(t)
            ds = vecnorm(circshift(t.line,-1)-t.line,2,2);
            for mu = [.75 .50]
                for fraction = [.76 .95]
                    a = lab.racing.lap_plan(t.map,mu,3.4,fraction);
                    t.verifyEqual(a(:,[1 3]),t.plan(:,[1 3]))
                    v = a(:,2);
                    v2 = v.^2;
                    ay = abs(a(:,3)).*v2;
                    ax = (circshift(v2,-1)-v2)./(2*ds);
                    t.verifyLessThanOrEqual(max(v),3.4)
                    t.verifyLessThanOrEqual(max(ay),mu*9.81*fraction+1e-10)
                    t.verifyLessThanOrEqual(max(ax),2.5+1e-10)
                    t.verifyGreaterThanOrEqual(min(ax),-3.5-1e-10)
                    t.verifyLessThanOrEqual(max(hypot(ax,ay)),mu*9.81+1e-10)
                end
            end
            wet = lab.racing.lap_plan(t.map,.50);
            t.verifyLessThanOrEqual(max(wet(:,2)-t.plan(:,2)),1e-10)
            t.verifyLessThan(min(wet(:,2)),min(t.plan(:,2)))
        end

        function seamAndDirection(t)
            % The speed plan must not depend on where the start is placed.
            k = 75;
            rotated = lab.racing.lap_plan(circshift(t.map,k,1),.75);
            t.verifyEqual(circshift(rotated,-k,1),t.plan,AbsTol=1e-8)
            reversed = lab.racing.lap_plan(flipud(t.map(:,[1 2 4 3])),.75);
            t.verifyEqual(-flipud(reversed(:,[1 3])),t.plan(:,[1 3]),AbsTol=1e-8)
        end
    end
end
