classdef TestRaceOptimizer < matlab.unittest.TestCase
    properties
        road
        initial
        seed
    end
    methods (TestClassSetup)
        function prepare(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            s = (0:.1:12)';
            t.road = [s s zeros(numel(s),3) .95*ones(numel(s),2) ...
                zeros(numel(s),2) 2.4*ones(numel(s),1) zeros(numel(s),1)];
            t.initial = [.11 .1 .05 1.85 .03];
            t.seed = zeros(20,2);
        end
    end
    methods (Test)
        function fourWheelSteps(t)
            % A saturated left request advances the wheel by 0.032 rad per
            % step. The four applied angles average to 0.048 rad.
            z = lab.racing.opt_step(t.road,[0 0 0 2 0],[.43 0]);
            yaw = 2*tan(.048)/.256;
            t.verifyEqual(z,[.08 0 .04*yaw 2-.04*(.15+.11*2*yaw) .128],AbsTol=1e-12)
        end

        function constrainedFeedback(t)
            [u,info,K,X] = lab.racing.opt_solve(t.road,t.initial,t.seed);
            t.verifyLessThan(info.after,info.before)
            t.verifyEqual(info.iterations,3)
            t.verifySize(K,[2 5 20])
            t.verifyEqual(X(1,:),t.initial)
            t.verifyEqual(X(2:end,:),lab.racing.opt_step(t.road,X(1:end-1,:),u),AbsTol=1e-12)
            t.verifyGreaterThanOrEqual(min(u),[-.466 -6])
            t.verifyLessThanOrEqual(max(u),[.434 6])
            t.verifyLessThan(u(1,1),0)
            t.verifyLessThan(abs(X(end,2)),abs(t.initial(2)))
            [linear,one] = lab.racing.opt_solve(t.road,t.initial,t.seed,struct('linear',true));
            t.verifyEqual(one.iterations,1)
            t.verifyGreaterThan(norm(linear-u),1e-4)
        end

        function multiplicativeNoise(t)
            % On a straight aligned trajectory only the longitudinal channel
            % moves. Its extra quadratic penalty reduces acceleration effort.
            x = [0 0 0 2 0];  % both accelerations remain below the hard limit
            a = lab.racing.opt_solve(t.road,x,t.seed,struct('iterations',1));
            b = lab.racing.opt_solve(t.road,x,t.seed,struct('iterations',1,'noise',.8));
            t.verifyLessThan(abs(b(1,2)),abs(a(1,2)))
            t.verifyEqual(b(:,1),zeros(20,1),AbsTol=1e-10)
        end

        function gpAndMargin(t)
            x = [0 .80 0 1.3 0];
            c = struct('basis',[1 0 0 .1 -.3],'inv',.75,'robust',true);
            [z,sigma] = lab.racing.opt_step(t.road,x,[0 0],c);
            t.verifyEqual(sigma,.5,AbsTol=1e-12)
            t.verifyEqual(z(3),.004,AbsTol=1e-12)
            t.verifyEqual(z(4),1.3-.04*(.15+.11*.13+.3),AbsTol=1e-12)
            [~,info] = lab.racing.opt_solve(t.road,x,t.seed,c);
            t.verifyEqual(info.reserve,.05,AbsTol=1e-12)
            t.verifyGreaterThanOrEqual(info.violation,.08-1e-12)
        end

        function lapLookupAndRelaxedMemory(t)
            theta = (0:40)'*2*pi/40;
            map = t.road(1:41,:);
            map(:,2:3) = [cos(theta) sin(theta)];
            map(:,4) = mod(theta+pi,2*pi)-pi;
            r = lab.racing.opt_at(map,[-.05;3.95;1.95],true);
            t.verifyEqual(r(1,:),r(2,:),AbsTol=1e-12)
            t.verifyEqual(r(3,4),1.95*pi/2,AbsTol=1e-12)
            cfg = struct('loop',true,'contour',true,'free_line',true,'iterations',1);
            x = [3.9 .1 0 2 0];
            [a,~,~,X] = lab.racing.opt_solve(map,x,t.seed,cfg);
            t.verifyGreaterThan(X(end,1),4)
            cfg.memory = [0 0 0 2 0 2;2 0 0 1.7 0 1.3;4 0 0 2 0 0];
            [b,info] = lab.racing.opt_solve(map,x,t.seed,cfg);
            t.verifyLessThan(info.after,info.before)
            t.verifyGreaterThan(norm(a-b),1e-4)
        end
    end
end
