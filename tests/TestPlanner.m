classdef TestPlanner < matlab.unittest.TestCase
    % Test the planner against the dynamics and the derivations in Chapters 5 and 6.
    methods (TestClassSetup)
        function useCartpoleFolder(t)
            src = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(src));
        end
    end

    methods (Test)
        function continuousAndRk4Jacobians(t)
            % Nonunit parameters and nonzero angular speed exercise the
            % trigonometric, centrifugal and input terms simultaneously.
            obj = struct('mc',1.4,'mp',0.7,'g',9.81,'l',1.3);
            s = [0.4; 1.2; -0.8; 1.7; -2.5];
            flow = @(q) lab.cartpole.cartpole_ct(q(1:4),q(5),obj);
            step = @(q) lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,q(1:4),q(5),obj,0.07);

            [~,Ac,Bc] = lab.cartpole.cartpole_ct(s(1:4),s(5),obj);
            [xnext,A,B] = lab.cartpole.dynamics_dt_rk4(@lab.cartpole.cartpole_ct,s(1:4),s(5),obj,0.07);

            t.verifyEqual([Ac Bc],centralDifference(flow,s),AbsTol=1e-8)
            t.verifyEqual([A B],centralDifference(step,s),AbsTol=1e-9)
            t.verifyEqual(xnext,step(s),AbsTol=1e-13)
        end

        function terminalCostCountedOnce(t)
            % Give the initial state, final state and force distinct weights.
            Xref = [1 2; 3 4; 5 6; 7 8];
            X = Xref + [2 0; 0 -3; 0 0; 0 0];
            expected = 0.5*(2*2^2 + 3*4^2 + 7*3^2);

            J = lab.cartpole.getCost(X,4,2*eye(4),3,2,Xref,7*eye(4));

            t.verifyEqual(J,expected,AbsTol=1e-12)
        end

        function referenceOptimizationAndNominalPlayback(t)
            [obj,dt,T] = lab.cartpole.nominal_model();
            goal = [0;pi;0;0];
            [Xd,Ud] = lab.cartpole.generate_ref_traj(zeros(4,1),obj,goal,dt,T);

            [X,U,d,K,J,info] = lab.cartpole.iLQR(@lab.cartpole.cartpole_ct,Xd',Ud,2);
            [Xrun,Urun] = lab.cartpole.execute_policy(X,U,K,obj,dt,struct('plant',obj));

            t.verifySize(Xd,[4 401])
            t.verifySize(Ud,[1 400])
            t.verifyEqual(Xd(:,2),[0;0;0.005;-0.005],AbsTol=1e-13)
            t.verifyLessThan(norm(Xd(:,end)-goal),0.01)
            t.verifySize(d,[1 1 400])
            t.verifySize(K,[1 4 400])
            t.verifyEqual(Xrun,X,AbsTol=1e-10)
            t.verifyEqual(Urun,U,AbsTol=1e-10)
            t.verifyEqual(J,0.5*(100*sum((X-Xd).^2,'all')+sum(U.^2)),AbsTol=1e-8)
            t.verifyEqual(info.cost(end),J,AbsTol=1e-10)
            t.verifyLessThan(J,info.cost(1))
            t.verifyTrue(all(diff(info.cost) <= 0))
        end

        function zeroSweepsReportsTheSeedCost(t)
            % No iterative updates, but a feasible seed and its gain remain.
            [~,~,~,~,J,info] = lab.cartpole.iLQR(@lab.cartpole.cartpole_ct,zeros(2,4),1,0);

            t.verifyEqual(info.cost,J,AbsTol=1e-12)
            t.verifyEmpty(info.alpha)
        end

        function measurementMovesTheSeedButNotTheTarget(t)
            % A three-interval tail gives a square reference in either orientation.
            task = struct('Xref',repmat([0;pi;0;0],1,4),'Uref',zeros(1,3),'maxiter',0);
            seed = lab.cartpole.design_policy("seed",task);
            x = [0.1;pi+0.02;0;0];
            plan = lab.cartpole.design_policy("MPC",task,struct('seed',seed,'x0',x));
            t.verifyEqual(plan.X(:,1),x)
            t.verifyEqual(plan.U(1),seed.K(:,:,1)*(x-seed.X(:,1)),AbsTol=1e-12)
            t.verifyEqual(plan.J,lab.cartpole.getCost(plan.X,plan.U,100*eye(4),...
                1,4,task.Xref),AbsTol=1e-12)
        end

        function additiveNoiseLeavesPolicyUnchanged(t)
            Xd = [zeros(1,5); linspace(0,0.1,5); zeros(2,5)];
            Ud = [1 -0.5 0.2 0];
            opts = struct('forceStd',0,'processStd',0.02);

            [X,U,d,K,J,info] = lab.cartpole.iLQR(@lab.cartpole.cartpole_ct,Xd',Ud,2);
            [Xn,Un,dn,Kn,Jn,noisy] = lab.cartpole.iLQG(@lab.cartpole.cartpole_ct,Xd',Ud,2,opts);

            t.verifyEqual(Xn,X,AbsTol=1e-12)
            t.verifyEqual(Un,U,AbsTol=1e-12)
            t.verifyEqual(dn,d,AbsTol=1e-12)
            t.verifyEqual(Kn,K,AbsTol=1e-12)
            t.verifyEqual(Jn,J,AbsTol=1e-12)
            t.verifyGreaterThan(noisy.localValue,info.localValue)
        end

        function finalStepTracePenalty(t)
            % Four independent additive channels, terminal Hessian 100*I.
            opts = struct('forceStd',0,'processStd',0.02);
            tracePenalty = 0.5 * 4 * 100 * opts.processStd^2;

            [~,~,~,~,J,info] = lab.cartpole.iLQG(@lab.cartpole.cartpole_ct,zeros(2,4),0,1,opts);

            t.verifyEqual(J,0,AbsTol=1e-12)
            t.verifyEqual(info.localValue,tracePenalty,AbsTol=1e-12)
        end

        function uprightAngleGainWithProportionalNoise(t)
            % Derive A and B independently from the RK4 polynomial of
            % the linearized equilibrium, as in the worked example.
            h = 0.05;
            M = [0 0 1 0; 0 0 0 1; 0 1 0 0; 0 2 0 0];
            T = h*eye(4) + h^2*M/2 + h^3*M^2/6 + h^4*M^3/24;
            A = eye(4)+T*M;
            B = T*[0;0;1;1];
            cross = 100*B'*A(:,2);
            curvature = 100*(B'*B);
            upright = repmat([0 pi 0 0],2,1);
            opts = struct('forceStd',0.5,'processStd',0);

            [~,~,~,K] = lab.cartpole.iLQR(@lab.cartpole.cartpole_ct,upright,0,1);
            [~,~,~,Kn] = lab.cartpole.iLQG(@lab.cartpole.cartpole_ct,upright,0,1,opts);

            t.verifyEqual(K(2),-cross/(1+curvature),AbsTol=1e-12)
            t.verifyEqual(Kn(2),-cross/(1+1.25*curvature),AbsTol=1e-12)
            t.verifyLessThan(abs(Kn(2)),abs(K(2)))
        end

        function changingHiddenLengthDoesNotChangeThePlan(t)
            % A no-data Robust_iLQG plan should equal iLQG, regardless of
            % how the plant used later for execution has been configured.
            plant = lab.cartpole.nominal_model();
            plant.l = 0.7;
            short = plant;
            Xd = repmat([0 0.25 0 -0.2],5,1);
            Ud = [1 0.2 -0.5 0];

            [X,U,d,K,J] = lab.cartpole.iLQG(@lab.cartpole.cartpole_ct,Xd,Ud,2);
            plant.l = 1.8;
            xShort = lab.cartpole.take_real_step(X(:,1),U(1),0.05,false,false,false,...
                false,struct('plant',short));
            xLong = lab.cartpole.take_real_step(X(:,1),U(1),0.05,false,false,false,...
                false,struct('plant',plant));
            t.verifyGreaterThan(norm(xShort-xLong),1e-5)
            [X2,U2,d2,K2,J2] = lab.cartpole.Robust_iLQG(Xd,Ud,2,[]);

            t.verifyEqual(X2,X,AbsTol=1e-12)
            t.verifyEqual(U2,U,AbsTol=1e-12)
            t.verifyEqual(d2,d,AbsTol=1e-12)
            t.verifyEqual(K2,K,AbsTol=1e-12)
            t.verifyEqual(J2,J,AbsTol=1e-12)
        end
    end
end

function F = centralDifference(f,s)
    delta = 1e-5*eye(5);
    F = zeros(4,5);
    for j = 1:5
        F(:,j) = (f(s+delta(:,j))-f(s-delta(:,j)))/(2e-5);
    end
end
