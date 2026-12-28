classdef TestRaceImu < matlab.unittest.TestCase
    % Verify timing, shared noise, bias observability and packet loss in 3.7.
    properties (Access=private)
        log
    end
    methods (TestClassSetup)
        function courseRoot(test)
            root = fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(root))
            test.log = chapter3_07(false);
        end
    end
    methods (Test)
        function clocksAndMount(test)
            r = test.log;
            a = r.packet;
            test.verifyEqual(a.byArrival(4:end,2),a.gyro(1:end-3,2))
            test.verifyEqual(a.byArrival(:,1),a.gyro(:,1))
            test.verifyEqual(r.t([1 end]),[14.2;17.4],'AbsTol',1e-12)
            test.verifyEqual(r.accel(:,:,3),a.front*a.rotation')
            test.verifyEqual(r.accel(:,1,4)-r.accel(:,1,3),.20*r.rates(:,4).^2,'AbsTol',1e-12)
            test.verifyLessThan(r.mount.forwardRms(4),r.mount.forwardRms(3))
            test.verifyGreaterThan(r.mount.leftRms(4),r.mount.forwardRms(4))
        end

        function covarianceAndCalibration(test)
            r = test.log;
            test.verifyEqual(r.weights,[9;4]/13,'AbsTol',1e-12)
            test.verifyEqual(r.confidence.rateStd(2)^2,.020^2+1/(1/.008^2+1/.012^2),'AbsTol',1e-12)
            test.verifyEqual(r.confidence.twoSigmaCoverage(2),erf(sqrt(2)),'AbsTol',1e-12)
            test.verifyLessThan(r.confidence.twoSigmaCoverage(1),.9)
            independent = chapter3_07(false,0);
            test.verifyEqual(independent.sigmaDeg(:,1),independent.sigmaDeg(:,2))
            test.verifyEqual(r.sigmaDeg(end,2),rad2deg(.01*sqrt(320+320^2/100)*r.confidence.rateStd(2)),...
                'AbsTol',1e-12)
        end

        function equivalentWithBothGyros(test)
            r = test.log;
            test.verifyEqual(r.pre.state(:,1),r.joint.state(:,1),'AbsTol',1e-12)
            test.verifyEqual(r.pre.state(:,2),r.joint.state(:,2:3)*r.weights,'AbsTol',1e-12)
            test.verifyEqual(r.pre.sigma,r.joint.sigma,'AbsTol',1e-12)
            test.verifyEqual(r.commonOpen.state(:,1)-r.angle(:,4),.01*(r.t-r.t(1)),'AbsTol',1e-12)
        end

        function switchingToBLosesOnlyOneChannel(test)
            r = test.log;
            cut = find(abs(r.t-16.2)<1e-9);
            test.verifyEqual(r.loss.state(1:cut,:),r.joint.state(1:cut,:))
            test.verifyEqual(r.loss.weights(cut:end,:),repmat([0 1],numel(r.t)-cut,1))
            test.verifyGreaterThan(r.loss.sigma(end),r.joint.sigma(end))
            test.verifyError(@() lab.racing.imu_heading(.01,[NaN NaN],zeros(2),eye(2),NaN,.01),'lab:ImuInput')
        end
    end
end
