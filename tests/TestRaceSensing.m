classdef TestRaceSensing < matlab.unittest.TestCase
    % Cross-check packet chronology, geometry and independent reference scores.
    methods (TestClassSetup)
        function courseRoot(test)
            root = fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(root))
        end
    end
    methods (Test)
        function incidentTimeline(test)
            r = chapter3_01(false);
            test.verifySize(r.actorInput,[435 10])
            test.verifyEqual(r.actorInput(431,1:4),r.focus{1,["yh","ph","vh","dh"]})
            test.verifyEqual(r.actorInput(431,5),-.36068821,'AbsTol',1e-7)
            test.verifyEqual([r.focus.sourceTime r.focus.t r.focus.deliveryTime],[17.16 17.20 17.24],'AbsTol',1e-10)
            test.verifyEqual([r.focus.acc r.focus.brake],[-.456141 .208043],'AbsTol',1e-6)
            test.verifyTrue(isnan(r.timeline.deliveryTime(end)))
            test.verifyEqual(r.terminal.t,17.40)
            test.verifyEqual(r.summary.status,["contact";"contact";"finished"])
            test.verifyEqual(r.summary.seconds,[17.40;5.96;35.08],'AbsTol',1e-8)
            test.verifyEqual(r.uncertainty.meanError(2),-.080517,'AbsTol',1e-6)
            test.verifyLessThan(r.correctedRmseM,.02)
        end

        function newRecordingMatchesOldControlClock(test)
            [z,truth,scan] = lab.racing.sensing_log();
            a = chapter3_01(false);
            old = a.pair.runs{2};
            p = lab.racing.sim1_parameters();
            cg = [truth.xR truth.yR]+p.lr*[cos(truth.psi) sin(truth.psi)];
            observed = [cg truth.psi truth.vx truth.delta];
            test.verifyEqual(z.t(1:4:end),old.t,'AbsTol',1e-10)
            test.verifyEqual(observed(1:4:end,:),old{:,["xCG","yCG","yaw","v","wheel"]},'AbsTol',1e-8)
            test.verifyEqual(z.deltaApplied(1:end-1),repelem(old.sent(1:end-1),4),'AbsTol',1e-8)
            test.verifyTrue(isnan(z.deltaApplied(end)))
            test.verifyEqual(z.omegaRear*p.wheelRadius,truth.vx,'AbsTol',1e-8)
            test.verifyEqual(size(scan),[4320 3])
        end

        function rightAngleMountAndBodyRotation(test)
            pose = [1 2 0;1 2 pi/2];
            xy = lab.racing.scan_points(pose,[0;0],[2;2],[.4 .1 pi/2]);
            test.verifyEqual(xy,[1.4 4.1;-1.1 2.4],'AbsTol',1e-12)
            test.verifyError(@() lab.racing.scan_points(pose,0,1,[0 0 0]),'lab:Scan')
        end

        function lidarCalibration(test)
            r = chapter3_02(false);
            test.verifyEqual(r.shiftM(:,2),.12137*ones(height(r.scan),1),'AbsTol',1e-12)
            test.verifyEqual(r.shiftM(:,3),2*sind(1)*r.scan.range,'AbsTol',1e-12)
            test.verifyEqual(r.calibration.correction,[-2;40])
            test.verifyLessThan(r.calibration.afterCm,r.calibration.beforeCm)
            test.verifyEqual(r.summary.wallCm,[2.922;7.428;6.116;8.633],'AbsTol',.01)
        end

        function quantizeTotalBeforeDifferencing(test)
            t = (0:4)';
            [counts,omega] = lab.racing.encoder_counts(t,.4*ones(5,1)*pi,2);
            test.verifyEqual(counts,[0;0;1;1;2])
            test.verifyTrue(isnan(omega(1)))
            test.verifyEqual(omega(2:end),pi*[0;1;0;1],'AbsTol',1e-14)
            test.verifyError(@() lab.racing.encoder_counts([0;0],[0;1],256),'lab:EncoderClock')
        end

        function sameSteeringReversal(test)
            r = chapter3_03(false);
            coarse = chapter3_03(false,256);
            test.verifyEqual(r.calibration.counts,10557)
            test.verifyLessThan(max(r.summary.wheelMaxRad),1e-7)
            test.verifyEqual(r.summary{4,["commandDeg","servoDeg","linearDeg"]},...
                [12.21294 1.21483 .42814],'AbsTol',1e-4)
            test.verifyLessThan(r.encoder.speed10Ms(4),coarse.encoder.speed10Ms(4))
            test.verifyLessThan(r.encoder.speed40Ms(4),r.encoder.speed10Ms(4))
            test.verifyEqual(r.traces(4).psiGyroRaw(end)-r.traces(4).psiGyro(end),.014,'AbsTol',1e-12)
        end

        function inertialAndWheelRoutesStaySeparate(test)
            z = lab.racing.sensing_log();
            a = lab.racing.dead_reckoning(z);
            % Stop at the 17.20 s decision, before its command arrives.
            % Removing the rest of the log must not change any prior pose.
            cut = find(abs(z.t-17.20)<1e-8);
            prefix = z(1:cut,:);
            prefix.deltaApplied(end) = NaN;
            early = lab.racing.dead_reckoning(prefix);
            for method = string(fieldnames(early))'
                test.verifyEqual(early.(method),a.(method)(1:cut,:),'AbsTol',1e-12)
            end
            z.omegaRear(:) = 0;
            z.deltaApplied(1:end-1) = 0;
            b = lab.racing.dead_reckoning(z);
            test.verifyEqual(a.imu,b.imu)
            test.verifyEqual(b.gyro(:,1:2),zeros(height(z),2))
            test.verifyEqual(a.gyroBias(:,3)-a.gyro(:,3),.01*z.t,'AbsTol',1e-10)
            test.verifyEqual(a.imu(:,3),a.gyro(:,3))
            test.verifyEqual(a.imuBias(:,3),a.imu(:,3))
        end

        function rejectMissingPhysicalStep(test)
            z = lab.racing.sensing_log();
            z(2,:) = [];
            test.verifyError(@() lab.racing.dead_reckoning(z),'lab:Odometry')
        end

        function odometryFromRest(test)
            r = chapter3_04(false);
            clean = chapter3_04(false,'',0,0);
            test.verifyEqual(clean.path.gyroBias,clean.path.gyro)
            test.verifyEqual(clean.path.imuBias,clean.path.imu)
            test.verifyEqual(r.reference(1,:),[0 0 0])
            test.verifySize(r.localM,[1641 5])
            test.verifyLessThan(r.wheelMaxRad,1e-7)
            test.verifyEqual(r.summary.endM,[15.6976;.72988;.82224;.57548;1.1961],'AbsTol',.001)
            test.verifyEqual(r.summary.firstWidthS,[2.47;2.87;2.40;8.20;4.18],'AbsTol',1e-9)
            test.verifyEqual(r.summary.turnErrorDeg(1),-575.555,'AbsTol',.01)
        end

        function lessonMenu(test)
            temp = test.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            book = run_lab(["3.1","3.4"],temp.Folder);
            test.verifyEqual([book{1}.lesson book{4}.lesson],[1 4])
            test.verifyEmpty(book{2})
            test.verifyTrue(isfile(fullfile(temp.Folder,'chapter3_04.png')))
            test.verifyError(@() run_lab(["3.2","2.1"]),'lab:Chapters')
            test.verifyError(@() run_lab("3.21"),'lab:Chapters')
        end
    end
end
