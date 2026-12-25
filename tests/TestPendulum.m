classdef TestPendulum < matlab.unittest.TestCase
    % Check the same discrete map used by the trackers and optimizers.
    methods (TestClassSetup)
        function addLabFolder(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function velocityUpdatesBeforeAngle(t)
            obj = lab.systems.pendulum();
            x = obj.step([pi/2;0],0);
            t.verifyEqual(x,[pi/2-0.024525;-0.4905],AbsTol=1e-14)
            [~,A] = obj.step([pi;0],0);
            [~,Adown] = obj.step([0;0],0);
            t.verifyGreaterThan(max(abs(eig(A))),1)
            t.verifyEqual(A(2,1),-Adown(2,1),AbsTol=1e-14)
        end

        function transitionDerivativesByDifferences(t)
            obj = lab.systems.pendulum(0.8,1.3,0.08);
            s = [0.72;-1.4;1.8];
            [~,A,B,D2] = obj.step(s(1:2),s(3));
            delta = 1e-5;
            E = delta*eye(3);
            for j = 1:3
                plus = s+E(:,j);
                minus = s-E(:,j);
                [xp,Ap,Bp] = obj.step(plus(1:2),plus(3));
                [xm,Am,Bm] = obj.step(minus(1:2),minus(3));
                t.verifyEqual((xp-xm)/(2*delta),[A B]*E(:,j)/delta,AbsTol=1e-9)
                dL = ([Ap Bp]-[Am Bm])/(2*delta);
                for i = 1:2
                    t.verifyEqual(dL(i,:),D2(j,:,i),AbsTol=1e-9)
                end
            end
        end

        function balanceAndTracking(t)
            [r,fig] = chapter03('off');
            t.addTeardown(@delete,fig)
            t.verifyEqual(string(fig.Visible),"off")
            t.verifyEqual(numel(findall(fig,'Type','axes')),4)
            b = r.balance;
            t.verifyLessThan(b.sweep.limitedError(8),1e-4)
            t.verifyGreaterThan(b.sweep.limitedError(9),0.1)
            t.verifyLessThan(max(b.sweep.unlimitedError),1e-4)
            t.verifyEqual(max(abs(b.applied(:,:,:,2)),[],'all'),2)
            t.verifyGreaterThan(max(abs(b.U(:,:,:,2)),[],'all'),2)

            s = r.tracking;
            p = s.problem;
            X = replay(p,p.Xref(:,1),p.Uref);
            t.verifyEqual(X,p.Xref,AbsTol=1e-8)
            t.verifyEqual(s.Kseq(:,:,end),b.K,AbsTol=1e-8)
            t.verifyGreaterThan(norm(s.Kseq(:,:,1)-b.K),1)
            t.verifyLessThan(s.runs(3).J,s.runs(2).J)
            t.verifyLessThan(s.runs(2).J,s.runs(1).J)
        end

        function affineCaseMatchesFiniteLQR(t)
            obj.dt = 0.1;
            obj.step = @affine_step;
            p = lab.problem_setup(obj,[1;-0.1],8,diag([2 1]),0.2,diag([20 8]));
            [~,A,B] = obj.step(p.x0,0);
            [K,P] = lab.control.finite_lqr(A,B,p.Q,p.R,p.Qf,8);
            for method = ["iLQR","DDP"]
                plan = lab.control.trajectory(p,ones(1,8),method,1);
                t.verifyEqual(plan.J,0.5*p.x0'*P(:,:,1)*p.x0,AbsTol=1e-11)
                t.verifyEqual(plan.Kseq,-K,AbsTol=1e-11)
                t.verifyEqual(plan.info.alpha,1)
            end
        end

        function firstPassAndSecondOrderCorrection(t)
            p = planning_problem();
            U0 = zeros(1,60);
            first = lab.control.trajectory(p,U0,"iLQR",0);
            t.verifyEqual(first.J,300*pi^2,AbsTol=1e-10)
            t.verifyEqual(first.kseq(1,1,end),0.75*pi/0.576875,AbsTol=1e-12)
            a = lab.control.trajectory(p,U0,"iLQR",1);
            b = lab.control.trajectory(p,U0,"DDP",1);
            % The first rollout is identical since sin(0)=0. Curvature
            % changes the *next* local direction on the resulting swing.
            t.verifyEqual(a.U,b.U,AbsTol=1e-12)
            t.verifyGreaterThan(max(abs(a.kseq(:)-b.kseq(:))),0.1)
            t.verifyEqual(a.info.stop,"iteration limit")
        end

        function dampingDoesNotChangeTheStoppingTest(t)
            p = planning_problem();
            p.R = 0.1;
            plan = lab.control.trajectory(p,zeros(1,60),"DDP",80);
            t.verifyTrue(any(plan.info.lambda>0))
            t.verifyGreaterThan(plan.info.attempts,numel(plan.info.alpha)+1)
            t.verifyTrue(all(diff(plan.info.cost)<0))
            t.verifyEqual(plan.info.stop,"small update")
            t.verifyEqual(plan.info.finalLambda,0)
            t.verifyLessThan(max(abs(plan.kseq(:))),1e-5)
        end

        function acceptedTrajectoriesAndTrueCost(t)
            [r,fig] = chapter04('off');
            t.addTeardown(@delete,fig)
            t.verifyEqual(string(fig.Visible),"off")
            t.verifyEqual(numel(findall(fig,'Type','axes')),4)
            p = r.problem;
            for plan = [r.iLQR r.DDP]
                info = plan.info;
                t.verifyEqual(info.stop,"small update")
                t.verifyEqual(numel(info.cost),numel(info.alpha)+1)
                t.verifyTrue(all(diff(info.cost)<0))
                t.verifyEqual(info.cost(end),lab.getCost(plan.X,plan.U,p),AbsTol=1e-10)
                t.verifyEqual(plan.X,replay(p,p.x0,plan.U),AbsTol=1e-12)
                t.verifyLessThan(norm(plan.X(:,end)-[pi;0]),0.01)
                t.verifyLessThan(plan.J,0.25*info.cost(1))
                % Perturb actual commands and rerun the nonlinear dynamics.
                for k = [1 23 60]
                    du = zeros(size(plan.U));
                    du(k) = 1e-5;
                    up = plan.U+du;
                    um = plan.U-du;
                    Jp = lab.getCost(replay(p,p.x0,up),up,p);
                    Jm = lab.getCost(replay(p,p.x0,um),um,p);
                    t.verifyLessThan(abs(Jp-Jm)/(2*du(k)),5e-4)
                end
            end
            t.verifyTrue(any(r.DDP.info.alpha<1))
        end
    end
end

function X = replay(p,x0,U)
    X = zeros(size(p.Xref));
    X(:,1) = x0;
    for k = 1:numel(U)
        X(:,k+1) = p.step(X(:,k),U(k));
    end
end

function p = planning_problem()
    obj = lab.systems.pendulum();
    p = lab.problem_setup(obj,[0;0],60,diag([5 1]),0.5,diag([300 30]));
    p.Xref(1,:) = pi;
end

function [xn,A,B,D2] = affine_step(x,u)
    A = [1 0.1;0 1];
    B = [0.005;0.1];
    xn = A*x+B*u;
    D2 = zeros(3,3,2);
end
