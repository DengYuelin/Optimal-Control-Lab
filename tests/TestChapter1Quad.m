classdef TestChapter1Quad < matlab.unittest.TestCase
    % Physical and numerical checks for lessons 1.13 to 1.15.
    properties (Access=private)
        lift
        attitude
        flight
    end

    methods (TestClassSetup)
        function runThreeExperiments(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            [t.lift,f] = chapter1_13('off'); delete(f)
            [t.attitude,f] = chapter1_14('off'); delete(f)
            [t.flight,f] = chapter1_15('off'); delete(f)
        end
    end

    methods (Test)
        function hoverAndMomentSigns(t)
            r = t.lift;
            m = r.model;
            t.verifyEqual(m.mix*m.hover,[m.mass*m.g;0;0;0],AbsTol=1e-13)
            t.verifyEqual(m.mix*[1;0;-1;0],[0;0;-2*m.arm;0],AbsTol=1e-13)
            t.verifyEqual(m.mix*[0;1;0;-1],[0;2*m.arm;0;0],AbsTol=1e-13)
            t.verifyEqual(m.mix*[1;-1;1;-1],[0;0;0;4*m.yawLever],AbsTol=1e-13)
            t.verifyEqual(r.runs(1).X,repmat(m.x0,1,numel(r.t)),AbsTol=1e-10)
        end

        function compensateWithoutAlteringPitch(t)
            r = t.lift;
            a = r.runs(2);
            b = r.runs(3);
            t.verifyEqual(a.X(4:7,:),b.X(4:7,:),AbsTol=1e-12)
            t.verifyLessThan(a.X(3,end),0.7)
            t.verifyEqual(b.X(3,:),ones(size(r.t)),AbsTol=1e-12)
            t.verifyGreaterThan(b.X(1,end),1)
            t.verifyEqual(b.X(8:13,end),zeros(6,1),AbsTol=1e-10)
            t.verifyGreaterThan(min(b.U,[],'all'),0)
            t.verifyLessThan(max(b.U,[],'all'),r.model.fmax)
        end

        function nonidentityPoseAndAntipode(t)
            x = t.flight.ref.X(:,80);
            d = linspace(-0.4,0.3,12)';
            perturbed = lab.quad.offset(x,d);
            t.verifyEqual(lab.quad.difference(perturbed,x),d,AbsTol=1e-12)
            x(4:7) = -x(4:7);
            t.verifyEqual(lab.quad.difference(perturbed,x),d,AbsTol=1e-12)
        end

        function halfTurnHasConsistentTieBreak(t)
            x = t.lift.model.x0;
            y = x;
            y(4:7) = [0;1;0;0];
            d = lab.quad.difference(y,x);
            y(4:7) = -y(4:7);
            t.verifyEqual(lab.quad.difference(y,x),d,AbsTol=1e-12)
            t.verifyEqual(d(4),pi,AbsTol=1e-12)
        end

        function feedbackInvariantToSign(t)
            r = t.attitude;
            t.verifyEqual(r.runs(2).U,r.runs(3).U,AbsTol=1e-12)
            t.verifyEqual(r.runs(2).X,r.runs(3).X,AbsTol=1e-12)
            t.verifyEqual(r.localGap,0,AbsTol=1e-12)
            t.verifyGreaterThan(r.naiveGap,1)
            t.verifyGreaterThan(r.summary.commandGap(1),1)
        end

        function localModelHasQuadraticRemainder(t)
            r = t.attitude;
            t.verifySize(r.A,[12 12])
            t.verifySize(r.B,[12 4])
            t.verifyLessThan(max(abs(eig(r.A-r.B*r.K))),1)
            e = r.check.errorNorm;
            t.verifyEqual(e(1:end-1)./e(2:end),4*ones(numel(e)-1,1),AbsTol=0.03)
        end

        function clockAndAllocation(t)
            r = t.flight;
            a = r.ref; b = r.fast;
            t.verifyEqual(a.X(1:3,:),b.X(1:3,:),AbsTol=1e-10)
            t.verifyEqual(b.acc,4*a.acc,AbsTol=1e-9)
            t.verifyEqual(a.X(8:13,[1 end]),zeros(6,2),AbsTol=1e-10)
            t.verifyEqual(r.demands.pass,[true;false])
            t.verifyLessThan(min(b.U,[],'all'),0)
            t.verifyGreaterThan(max(b.U,[],'all'),r.model.fmax)
            f = sum(a.U,1).*lab.quad.up(a.X(4:7,1:end-1));
            t.verifyEqual(f,r.model.mass*(a.acc(:,1:end-1)+[0;0;r.model.g]),AbsTol=1e-10)
            w = a.X(11:13,1:end-1);
            tau = r.model.inertia.*a.alpha(:,1:end-1)+cross(w,r.model.inertia.*w);
            t.verifyEqual(r.model.mix(2:4,:)*a.U,tau,AbsTol=1e-10)
        end

        function discreteFeasibility(t)
            r = t.flight;
            X = [r.runs(1).X(:,1:end-1) r.runs(2).X(:,1:end-1) r.runs(3).X(:,1:end-1)];
            target = [r.runs(1).X(:,2:end) r.runs(2).X(:,2:end) r.runs(3).X(:,2:end)];
            next = lab.quad.step(X,[r.runs.U],r.ref.h,r.model);
            t.verifyEqual(next,target,AbsTol=1e-11)
            t.verifyEqual(vecnorm(X(4:7,:)),ones(1,size(X,2)),AbsTol=1e-12)
            t.verifyLessThan(max(r.summary.peakPosition),r.model.radius)
            t.verifyLessThan(max(r.summary.maxN),r.model.fmax)
            t.verifyGreaterThan(min(r.summary.minN),0)
            t.verifyLessThan(max(r.summary.peakTiltDeg),rad2deg(r.model.maxTilt))
        end

        function improveOnTheSameTask(t)
            r = t.flight;
            t.verifyEqual(r.runs(2).X(:,1),r.runs(3).X(:,1),AbsTol=1e-12)
            t.verifySize(r.K,[4 12 numel(r.ref.t)-1])
            t.verifySize(r.L,size(r.K))
            t.verifyGreaterThan(norm(r.K(:,:,50)-r.K(:,:,100),'fro'),0.1)
            t.verifyEqual(r.history.J([1 end]),r.summary.J(2:3),AbsTol=1e-9)
            t.verifyTrue(all(diff(r.history.J)<0))
            t.verifyLessThan(r.history.J(end),0.99*r.history.J(1))
        end

        function signChangeReplay(t)
            f = lab.quad.replay(t.attitude,struct('visible','off','time',0.2));
            t.addTeardown(@delete,f)
            bars = findobj(f,'Type','Bar');
            t.verifyEqual(bars.YData(:),t.attitude.runs(2).U(:,11),AbsTol=1e-12)
        end

        function recordedPoseReplay(t)
            f = lab.quad.replay(t.flight,struct('visible','off','time',1.2));
            t.addTeardown(@delete,f)
            t.verifyEqual(string(f.Visible),"off")
            bars = findobj(f,'Type','Bar');
            t.verifyEqual(bars.YData(:),t.flight.runs(3).U(:,31),AbsTol=1e-12)
        end
    end
end
