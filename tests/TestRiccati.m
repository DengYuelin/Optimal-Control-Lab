classdef TestRiccati < matlab.unittest.TestCase
    % Independent checks for the sign convention u = -K*e and the horizon.
    methods (TestClassSetup)
        function addLabFolder(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function continuousStabilizingRoot(t)
            Q = diag([16 1]);
            R = 0.25;
            A = [0 1;0 0];
            B = [0;1];
            [K,P] = lab.control.continuous_lqr(1,Q,R);

            t.verifyEqual(K,[8 sqrt(20)],AbsTol=1e-12)
            t.verifyEqual(Q+A'*P+P*A-P*B*K,zeros(2),AbsTol=1e-12)
            t.verifyLessThan(max(real(eig(A-B*K))),0)
        end

        function discreteRiccatiFixedPoint(t)
            sys = lab.systems.double_integrator(2,0.1);
            A = sys.A;
            B = sys.B;
            Q = [4 1;1 3];
            R = 0.4;
            [K,P] = lab.control.discrete_lqr(A,B,Q,R);
            residual = Q + A'*P*A - A'*P*B*K - P;

            t.verifyEqual((R+B'*P*B)*K,B'*P*A,AbsTol=1e-8)
            t.verifyLessThan(norm(residual,'fro')/norm(P,'fro'),1e-8)
            t.verifyLessThan(max(abs(eig(A-B*K))),1)
            t.verifyGreaterThan(min(K),0)
        end

        function infiniteTerminalValueKeepsEveryGainFixed(t)
            sys = lab.systems.double_integrator(1,0.05);
            Q = diag([16 1]);
            [K,P] = lab.control.discrete_lqr(sys.A,sys.B,Q,0.25);
            [Ks,Ps] = lab.control.finite_lqr(sys.A,sys.B,Q,0.25,P,16);

            t.verifyEqual(Ks,repmat(K,1,1,16),AbsTol=1e-6)
            t.verifyEqual(Ps,repmat(P,1,1,17),AbsTol=1e-5)
        end

        function lastCommandByHand(t)
            sys = lab.systems.double_integrator(1,0.05);
            Qf = diag([400 25]);
            [K,P] = lab.control.finite_lqr(sys.A,sys.B,eye(2),0.25,Qf,3);

            t.verifySize(K,[1 2 3])
            t.verifySize(P,[2 2 4])
            t.verifyEqual(P(:,:,4),Qf,AbsTol=1e-12)
            t.verifyEqual(K(:,:,3),[0.5 1.275]/0.313125,AbsTol=1e-12)
        end

        function noTerminalCostMeansNoLastPush(t)
            sys = lab.systems.double_integrator(1,0.2);
            Q = diag([4 2]);
            [K,P] = lab.control.finite_lqr(sys.A,sys.B,Q,1,zeros(2),2);

            t.verifyEqual(K(:,:,2),zeros(1,2),AbsTol=1e-14)
            t.verifyEqual(P(:,:,2),Q,AbsTol=1e-14)
            t.verifyGreaterThan(norm(K(:,:,1)),0)
        end

        function varyingMatricesMatchTwoCommandMinimum(t)
            % Eliminate both future states. The stacked state errors are
            % F*e1 + G*[u1;u2], so a single dense solve gives both commands.
            A = cat(3,[1 0.2;0 1],[1 0.3;0 0.9]);
            B = cat(3,[0.02;0.2],[0.09;0.6]);
            Q = cat(3,diag([2 3]),[6 1;1 2]);
            R = reshape([0.4 1.7],1,1,2);
            Qf = diag([9 5]);
            F = [eye(2); A(:,:,1); A(:,:,2)*A(:,:,1)];
            G = [zeros(2); B(:,:,1) zeros(2,1); A(:,:,2)*B(:,:,1) B(:,:,2)];
            W = blkdiag(Q(:,:,1),Q(:,:,2),Qf);
            Hqp = G'*W*G + diag(R(:));
            U = -(Hqp \ (G'*W*F));           % one column per unit initial error
            [K,P] = lab.control.finite_lqr(A,B,Q,R,Qf,2);
            E2 = A(:,:,1)-B(:,:,1)*K(:,:,1);

            t.verifyEqual([-K(:,:,1);-K(:,:,2)*E2],U,AbsTol=1e-11)
            t.verifyEqual(P(:,:,1),F'*W*(F+G*U),AbsTol=1e-11)
        end

        function integralFeedbackCancelsConstantForce(t)
            sys = lab.systems.double_integrator(2,0.1);
            C = [1 0];
            A = [sys.A zeros(2,1);sys.dt*C 1];
            B = [sys.B;0];
            Q = diag([16 1]);
            [K,P] = lab.control.integral_lqr(sys.A,sys.B,Q,0.25,C,sys.dt,25);
            closed = A-B*K;
            push = 1.5;
            equilibrium = (eye(3)-closed) \ (B*push);

            t.verifyGreaterThan(K(3),0)
            t.verifyLessThan(max(abs(eig(closed))),1)
            t.verifyEqual(equilibrium,[0;0;push/K(3)],AbsTol=1e-10)
            t.verifyEqual(P-closed'*P*closed,blkdiag(Q,25)+K'*0.25*K,AbsTol=1e-6)
        end

        function compareWithControlSystemToolbox(t)
            t.assumeTrue(license('test','Control_Toolbox') && ...
                exist('dlqr','file')~=0 && exist('lqr','file')~=0)
            sys = lab.systems.double_integrator(2,0.1);
            Q = diag([9 2]);
            R = 0.7;
            [Kc,Pc] = lab.control.continuous_lqr(2,Q,R);
            [Kd,Pd] = lab.control.discrete_lqr(sys.A,sys.B,Q,R);
            [KcRef,PcRef] = lqr([0 1;0 0],[0;0.5],Q,R);
            [KdRef,PdRef] = dlqr(sys.A,sys.B,Q,R);

            t.verifyEqual(Kc,KcRef,AbsTol=1e-10)
            t.verifyEqual(Pc,PcRef,AbsTol=1e-10)
            t.verifyEqual(Kd,KdRef,AbsTol=1e-7)
            t.verifyEqual(Pd,PdRef,AbsTol=1e-6)
        end
    end
end
