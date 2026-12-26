classdef TestCartpoleLab < matlab.unittest.TestCase
    % Check the chapter interfaces and their experimental comparisons.
    methods (TestClassSetup)
        function useRoot(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(root));
        end
    end
    methods (Test)
        function lengthNeedsExcitation(t)
            obj = lab.cartpole.nominal_model();
            t.verifyError(@() lab.cartpole.fit_length(zeros(4,3),[0 0],obj,0.05),...
                'lab:Unexcited')
        end

        function lengthOutsideTrainingExample(t)
            [obj,dt] = lab.cartpole.nominal_model();
            plant = obj;
            plant.l = 0.817;
            [X,U] = lab.cartpole.execute_policy(zeros(4,4),[2 -1 0.1],...
                zeros(1,4,3),obj,dt,struct('plant',plant));
            estimated = lab.cartpole.fit_length(X,U,obj,dt);
            t.verifyEqual(estimated,plant.l,AbsTol=1e-7)
        end

        function compareThreeLengths(t)
            [r,f] = chapter05('off');
            t.addTeardown(@delete,f)
            t.verifyNumElements(findall(f,'Type','axes'),4)
            t.verifyEqual(r.lhat,1.3,AbsTol=1e-7)
            t.verifyEqual(r.runs(2).J,r.runs(3).J,RelTol=1e-7)
            t.verifyLessThan(r.runs(2).J,r.runs(1).J)
            t.verifyEqual(r.trials.J,[r.runs.J]')
            t.verifyEqual(r.Xref(:,2),[0;0;0.005;-0.005],AbsTol=1e-12)
        end

        function additiveNoiseAndSensorFailures(t)
            before = rng;
            [r,f] = chapter06('off');
            t.addTeardown(@delete,f)
            t.verifyEqual(rng,before)
            t.verifyNumElements(findall(f,'Type','axes'),4)
            t.verifyLessThan(r.additiveGainError,1e-10)
            t.verifyEqual(r.trials.J(1:20),r.trials.J(21:40),AbsTol=1e-7)
            t.verifyGreaterThan(norm(r.plans(3).U-r.plans(4).U),0.01)
            t.verifyEqual(r.sensors.failed,sum(~reshape(r.sensorTrials.finite,20,[]),1)')
            t.verifyGreaterThan(sum(r.sensors.failed),0)
            t.verifyTrue(all(isnan(r.sensors.meanJ(r.sensors.failed>0))))
        end

        function replanAfterAnUnseenPush(t)
            folder = t.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            before = rng;
            book = run_lab(8,folder.Folder);
            r = book{8};
            t.verifyTrue(isfile(fullfile(folder.Folder,'chapter08.png')))
            t.verifyEqual(rng,before)
            t.verifyLessThan(r.gainError,1e-8)
            t.verifySize(r.runs,[3 2])
            t.verifyTrue(all(isfinite(r.summary.J)))
            t.verifyEqual(r.summary.J,[r.runs.J]')

            % Both strategies see the same long pole and external force.
            fixed = r.runs(1,1);
            plan = r.plans(1);
            k = find(r.push,1);
            t.verifyEqual(fixed.U(k),plan.U(k)+plan.K(:,:,k)*(fixed.X(:,k)-plan.X(:,k)))
            t.verifyEqual(r.runs(2,1).U(1),plan.U(1))
            mpc = r.runs(3,2);
            predicted = mpc.predictions;
            t.verifyEqual(mpc.U,cellfun(@(a) a.U(1),predicted))
            t.verifyEqual(predicted{k+1}.X(:,1),mpc.X(:,k+1))
            t.verifyEqual(mpc.X(:,k+1),lab.cartpole.take_real_step(...
                mpc.X(:,k),mpc.U(k)+r.push(k),0.05),AbsTol=1e-12)
            t.verifyGreaterThan(abs(mpc.U(k+1)-predicted{k}.U(2)),0.1)
            t.verifyEqual(cellfun(@(a) numel(a.U),predicted),min(mpc.H,100:-1:1))
            t.verifyEqual(mpc.J,lab.cartpole.getCost(mpc.X,mpc.U,100*eye(4),...
                1,numel(r.tseq),r.Xref),AbsTol=1e-10)
        end

        function reproduceGPExperiments(t)
            before = rng;
            [r,f] = chapter07('off');
            t.addTeardown(@delete,f)
            t.verifyEqual(rng,before)
            t.verifyNumElements(findall(f,'Type','axes'),4)
            t.verifyEqual([r.learned.samples],0:400:1600)
            t.verifyEmpty(r.learned(1).noiseGP)
            t.verifyFalse(isfield(r.known,'noiseGP'))
            t.verifyEqual(r.learned(end).noiseGP.count,1600)
            t.verifySize(r.learned(end).GP.inputs,[5 300])
            t.verifyEqual(r.learned(1).U,r.baseline.plans(1).U,AbsTol=1e-10)
            t.verifyEqual(r.baseline.validation.observed,(0:400:1600)')
            t.verifyEqual(height(r.baseline.trials),160)
            t.verifyEqual(height(r.baseline.sensorTrials),120)
            t.verifyEqual(height(r.trials),80)
            t.verifyEqual(r.trials.seed,repmat((12001:12020)',4,1))
            t.verifyEqual(r.calibration.count(1),4000)
            t.verifyLessThan(r.calibration.learnedKL(1),r.calibration.pooledKL(1))
            % GP_iLQG 4026688, fixed execution seeds. Keep a numerical tolerance
            % for the iterative DARE and floating-point differences.
            t.verifyEqual(r.baseline.summary.meanJ([1 2 6 8]),...
                [6426.29;6491.68;1489.65;1232.86],AbsTol=0.05)
            t.verifyEqual(r.summary.meanJ,[1651.20;1655.32;1756.50;1670.70],AbsTol=0.05)
        end
    end
end
