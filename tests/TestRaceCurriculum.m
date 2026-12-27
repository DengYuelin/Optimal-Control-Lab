classdef TestRaceCurriculum < matlab.unittest.TestCase
    % Cross-check the syllabus entry points with recorded WSL outputs.
    methods (TestClassSetup)
        function root(t)
            folder = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(folder));
        end
    end
    methods (Test)
        function oneControllerTwoPlants(t)
            out = t.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            book = run_lab(["2.1","2.2"],out.Folder);
            t.verifyNumElements(book,20)
            t.verifyTrue(isfile(fullfile(out.Folder,'chapter2_02.png')))
            t.verifyTrue(all(book{1}.summary.status=="finished"))
            t.verifyEqual(book{2}.port.ticks,[418;212])
            t.verifyLessThan(max(book{2}.port{:,3:end},[],'all'),1e-9)
            t.verifyTrue(all(book{2}.summary.status=="contact"))
            t.verifyError(@() run_lab(["1.1","2.1"]),'lab:Chapters')
            t.verifyError(@() run_lab("2.21"),'lab:Chapters')
        end

        function rejectChangedMemory(t)
            folder = t.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            file = 'port-1.2.csv';
            a = readmatrix(fullfile(fileparts(which('chapter2_02')),'data','RCA2',file));
            a(12,7) = a(12,7)+.01;
            writematrix(a,fullfile(folder.Folder,file))
            t.verifyError(@() chapter2_02('off',folder.Folder),'lab:PortMismatch')
        end

        function fourClocks(t)
            [r,f] = chapter2_03('off');
            t.addTeardown(@delete,f)
            t.verifyEqual(unique(r.physics.stepMs),[2.5;5;10;20])
            t.verifyEqual(r.exchange.oldestObsMs,[0;0;0;0;20;20;40;40])
            t.verifyEqual(r.exchange.oldestCmdMs,[30;30;30;30;50;50;70;70])
            for k = 1:height(r.exchange)
                a = r.packets{k};
                t.verifyEqual(1000*max(a.observationAge(a.tick>0)),r.exchange.oldestObsMs(k),'AbsTol',1e-6)
                t.verifyEqual(1000*max(a.commandAge),r.exchange.oldestCmdMs(k),'AbsTol',1e-6)
            end
            clockFigure = lab.racing.plot_clocks(r,'off');
            t.addTeardown(@delete,clockFigure)
            t.verifyNumElements(findall(clockFigure,'Type','axes'),3)
            t.verifyEqual(r.exchange.status(5),"timeout")
        end

        function policyAndReference(t)
            [r,f] = chapter2_07('off');
            t.addTeardown(@delete,f)
            t.verifyEqual(sort(r.parity.mode),["ilqg";"ilqr"])
            t.verifyLessThan(r.parity.after,r.parity.before)
            [r,f] = chapter2_13('off');
            t.addTeardown(@delete,f)
            t.verifyEqual(r.normal(:,1),r.low(:,1),'AbsTol',1e-12)
            t.verifyLessThan(r.summary.rmsCm(4),r.summary.rmsCm(3))
            t.verifyGreaterThan(r.summary.seconds(4),r.summary.seconds(3))
            t.verifyEqual(r.original.lesson,"2.13")
        end

        function gripNeedsExcitation(t)
            [r,f] = chapter2_14('off');
            t.addTeardown(@delete,f)
            t.verifyTrue(any(abs(r.belief.logRatio)>.1))
            t.verifyTrue(all(r.belief.pLow>=0 & r.belief.pLow<=1))
            % With no steering, both hypotheses are identical.
            z = table((0:10)'*.04,zeros(11,1),zeros(11,1),2*ones(11,1),zeros(11,1),...
                'VariableNames',{'t','sh','ph','vh','dh'});
            b = lab.racing.grip_belief(r.pair.route,z);
            t.verifyEqual(b.pLow,[.5;.5])
        end

        function distinguishDelayFromComputation(t)
            [r,f] = chapter2_20('off');
            t.addTeardown(@delete,f)
            [report,history] = lab.racing.incident_audit(r);
            t.verifyEqual(report.ticks,[923;435])
            t.verifyEqual(report.late,[0;0])
            t.verifyLessThan(report.queueError,1e-7)
            t.verifyEqual(report.meanObsErrorM,[-.08;-.08],'AbsTol',.002)
            trace = history{2};
            row = trace(abs(trace.time-17.20)<1e-6,:);
            t.verifyEqual([row.kinematicRate row.yawRate],[-5.92 -1.54],'AbsTol',.01)
            r.pair.runs{2}.sent(25) = 0;
            t.verifyError(@() lab.racing.incident_audit(r),'lab:Queue')
        end

        function predictionAndTerminalMemory(t)
            [r,f] = chapter2_15('off');
            t.addTeardown(@delete,f)
            t.verifyEqual(r.oneStep{'GP',:},[r.prediction.yawGP r.prediction.accelGP],'AbsTol',1e-6)
            t.verifyLessThan(r.oneStep{'tanh',:},r.oneStep{'base',:})
            [r,f] = chapter2_16('off');
            t.addTeardown(@delete,f)
            t.verifyEqual(r.screen.flaggedSamples,[4;197])
            t.verifyEqual(r.early.lesson,"2.16")
            t.verifyEqual(height(r.summary),12)
            t.verifyEqual(numel(unique(r.summary.mode)),4)
            t.verifyFalse(any(r.summary.status~="finished"))
        end
    end
end
