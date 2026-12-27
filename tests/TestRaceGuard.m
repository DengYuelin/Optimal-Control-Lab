classdef TestRaceGuard < matlab.unittest.TestCase
    % Audit recorded C++ decisions using MATLAB and the original map.
    methods (TestClassSetup)
        function useCourse(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root))
        end
    end

    methods (Test)
        function timingAndRecovery(t)
            [r,fig] = chapter2_11('off');
            t.addTeardown(@() close(fig))
            t.verifyEqual(r.original.summary.mode,["cold";"warm";"late";"failed"])
            t.verifyEqual(r.summary.forced,[0;2])
            t.verifyEqual(r.summary.discard,[0;5])
            a = r.runs{2};
            t.verifyEqual(a.measured(1:end-1),double(a.us(1:end-1)>4e4))
            t.verifyEqual(a.tick(a.discard==1),[82;83;101;120;138])
            t.verifyEqual(a.reason(a.discard==1),...
                ["forcedLate";"forcedLate";"invalid";"unfinished";"infeasible"])
            t.verifyEqual(a.tick(a.reason=="recover"),[84;102;121;139])
            t.verifyFalse(any(a.warm(a.reason=="recover")))
            t.verifyEqual(a.sent(83:84),repmat(a.sent(82),2,1))
            t.verifyEqual(a.brake(83:84),[a.brake(82);-1.5])
            t.verifyTrue(isnan(a.ph(102)))
            t.verifyEqual(a.brake(102),-1.5)
            t.verifyGreaterThan(a.updateNorm(121),1e-3)
            t.verifyEqual(a.brake(121),a.brake(120))
            t.verifyGreaterThan(r.shortest,a.gate(139))
            t.verifyEqual(a.brake(139),-6)
            b = r.replay;
            t.verifyEqual(numel(unique(b.source)),5)
            t.verifyEqual(b.brake(b.tick==82),b.brake(b.tick==81))
            t.verifyEqual(b.brake(b.tick==83),-1.5*ones(5,1))
            t.verifyEqual(b.reason(b.tick==84),repmat("recover",5,1))
            t.verifyEqual(b.brake(b.rejected==1),b.originalAcc(b.rejected==1))
        end

        function queuedBarrierAndBackup(t)
            [r,fig] = chapter2_12('off');
            t.addTeardown(@() close(fig))
            q = r.audit(r.audit.regular,:);
            t.verifyEqual(q.h,q.hCpp,AbsTol=1e-6)
            t.verifyEqual(q.upper,q.upperCpp,AbsTol=1e-5)
            t.verifyLessThan(max(abs(q.error)),1e-5)
            t.verifyGreaterThanOrEqual(min(q.slack),-1e-6)
            t.verifyLessThan(r.summary.minReserve(3),0)
            t.verifyGreaterThan(r.summary.minReserve(4),0)
            b = r.runs{5};
            t.verifyFalse(any(b.changed(1:150)))
            t.verifyTrue(all(b.takeover(151:154)))
            t.verifyTrue(all(b.upper(151:154)==-inf))
            t.verifyEqual(b.brake(151:154),-3.5*ones(4,1))
            t.verifyEqual(b.appliedAcc(151),b.brake(150))
            t.verifyEqual(b.appliedAcc(152),-3.5)
        end

        function boundedResidual(t)
            r = lab.racing.guard_residual();
            t.verifyEqual(r.train.steps,855)
            t.verifyEqual(r.train.seed,21802)
            t.verifyEqual(r.train.mu,.75)
            t.verifyEqual(r.fit,r.weights,AbsTol=1e-9)
            t.verifyLessThan(max(r.maxError,[],'all'),1e-6)
            t.verifyEqual(unique(r.summary.seed),21801)
            t.verifyEqual(unique(r.summary.mu),.60)
            t.verifyEqual(r.summary.protect,[0;1;0;1])
            t.verifyEqual(unique(r.summary.status),"finished")
            for j = 1:4
                a = r.runs{j};
                t.verifyFalse(any(a.warm==1))
                if j>2
                    diffU = [a.steer-a.baseSteer a.acc-a.baseAcc];
                    t.verifyLessThanOrEqual(max(abs(diffU(1:end-1,:)),[],1),[.04 .8]+1e-8)
                    t.verifyGreaterThan(max(abs(diffU(1:end-1,:)),[],1),[.001 .01])
                end
            end
        end

        function speedPolicyAndFactorialDesign(t)
            [r,fig] = chapter2_18('off');
            t.addTeardown(@() close(fig))
            t.verifyEqual(height(r.residual.summary),4)
            t.verifyEqual(r.summary.policy,repelem(["fixed";"distilled";"direct"],2))
            t.verifyEqual(r.summary.protect,repmat([0;1],3,1))
            t.verifyEqual(r.targets.fixed,r.route(1:end-1,10),AbsTol=1e-8)
            t.verifyEqual(r.fit,r.weights,AbsTol=1e-9)
            t.verifyEqual(r.speed,r.targets.distilled,AbsTol=1e-8)
            t.verifyGreaterThan(r.fitRmse,0)
            t.verifyLessThan(r.fitRmse,.25)
            t.verifyEqual(unique(r.summary.seed),21801)
            t.verifyEqual(unique(r.summary.mu),.60)
            t.verifyEqual(unique(r.summary.status),"finished")
            for j = 1:numel(r.runs)
                a = r.runs{j};
                t.verifyEqual(sum(a.changed==1),r.summary.changed(j))
                t.verifyEqual(sum(a.takeover==1),r.summary.takeover(j))
                effort = .04*sum((a.appliedSteer(1:end-1)/.45).^2 + ...
                    (a.appliedAcc(1:end-1)/6).^2);
                t.verifyEqual(effort,r.summary.effort(j),AbsTol=1e-7)
                if r.summary.protect(j)==1
                    t.verifyGreaterThan(r.summary.changed(j),0)
                else
                    t.verifyEqual(r.summary.changed(j),0)
                end
            end
        end
    end
end
