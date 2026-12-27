classdef TestChapter1Cart < matlab.unittest.TestCase
    % Teaching invariants shared by the three numbered cart lessons.
    properties (Access=private)
        book
        folder
    end
    methods (TestClassSetup)
        function runLessons(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            tmp = t.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            t.folder = tmp.Folder;
            t.book = run_lab(["1.3" "1.1" "1.2"],t.folder);
        end
    end
    methods (Test)
        function selectByLessonNumber(t)
            names = ["chapter1_01.png" "chapter1_02.png" "chapter1_03.png"];
            t.verifyTrue(all(isfile(fullfile(t.folder,names))))
            t.verifyError(@() run_lab("1.0"),'lab:Chapters')
            t.verifyError(@() run_lab(["1.3" "1.3"]),'lab:Chapters')
            t.verifyEqual(t.book{1}.design.K,t.book{2}.design.K,AbsTol=1e-12)
            t.verifyEqual(t.book{1}.design.K,t.book{3}.design.K,AbsTol=1e-12)
        end

        function changingDesignKeepsTheScoringRule(t)
            r = t.book{1};
            s = r.weights.scores;
            t.verifyEqual(r.weights.problem.R,r.regulation.problem.R,AbsTol=1e-12)
            t.verifyGreaterThan(s.positionRMSE(1),s.positionRMSE(2))
            t.verifyGreaterThan(s.positionRMSE(3),s.positionRMSE(2))
            t.verifyLessThan(s.peakForce(3),s.peakForce(2))
        end

        function deadlinesShareTheSameRiccatiTail(t)
            r = t.book{1};
            n = size(r.design.Kshort,3);
            t.verifyEqual(r.longer.problem.Qf,r.deadline.problem.Qf,AbsTol=1e-12)
            t.verifyEqual(r.design.Klong(:,:,n+1:end),r.design.Kshort,AbsTol=1e-12)
            t.verifyEqual(r.longer.runs(1).X(:,1:n+1),r.deadline.runs(1).X,AbsTol=1e-12)
            t.verifyLessThan(r.summary.J([2 4]),r.summary.J([1 3]))
            t.verifyEqual(r.summary.endVelocity(2),r.deadline.runs(2).X(2,end),AbsTol=1e-12)
            t.verifyGreaterThan(abs(r.summary.endVelocity(2)),0.1)
        end

        function combinedReferenceAndPush(t)
            r = t.book{2};
            p = r.combined.problem;
            x = r.combined.runs;
            obj = r.design.plant;
            t.verifyEqual(p.Xref(:,2:end),obj.A*p.Xref(:,1:end-1)+obj.B*p.Uref,AbsTol=1e-12)
            t.verifyEqual(p.bias,r.bias.problem.bias,AbsTol=1e-12)
            t.verifyEqual([x(1).U(1) x(2).U(1) x(3).U(1) x(4).U(1)],[0 1 0 1],AbsTol=1e-12)
            t.verifyEqual(r.summary.endOffset,[1;1;0;0]/r.design.K(1),AbsTol=1e-5)
            t.verifyEqual(x(4).X-p.Xref,r.bias.runs(2).X,AbsTol=1e-12)
        end

        function reverseThePush(t)
            [r,fig] = chapter1_02('off',-1);
            t.addTeardown(@delete,fig)
            t.verifyEqual(r.bias.runs(1).X(1,end),-1/r.design.K(1),AbsTol=1e-5)
            t.verifyEqual(r.bias.runs(2).U(end),1,AbsTol=1e-4)
            t.verifyEqual(r.tracking.runs(2).X,t.book{2}.tracking.runs(2).X,AbsTol=1e-12)
        end

        function changeTheInformationNotTheGain(t)
            r = t.book{3};
            x = r.position.runs;
            t.verifyEqual(x(2).sensorNoise,x(3).sensorNoise,AbsTol=1e-12)
            t.verifyEqual(x(2).forceNoise,x(3).forceNoise,AbsTol=1e-12)
            t.verifyEqual(x(3).U,-r.design.K*x(3).Xfbk(:,1:end-1),AbsTol=1e-12)
            t.verifyLessThan(r.summary.velocityEstimateRMSE(3),r.summary.velocityEstimateRMSE(2))
            t.verifyLessThan(r.readingGap,1e-12)
            t.verifyLessThan(r.commandGap,1e-12)
            t.verifyEqual(r.displaced.runs.X(1,:)-r.biased.runs.X(1,:),...
                0.15*ones(size(r.biased.runs.Z)),AbsTol=1e-12)
        end

        function posteriorLossAndFirstCommand(t)
            r = t.book{3};
            s = r.bayes.scores;
            t.verifyEqual(r.bayes.reading,r.biased.runs.Z(1),AbsTol=1e-12)
            t.verifyEqual(s.estimate,[0;0.06],AbsTol=1e-12)
            t.verifyEqual(s.force,[0;-0.06*r.design.K(1)],AbsTol=1e-12)
            t.verifyEqual(s.mse,[0.009;0.0054],AbsTol=1e-12)
            t.verifyEqual(s.exactProbability,[0.6;0],AbsTol=1e-12)
        end

        function priorAtTieAndEndpoint(t)
            K = t.book{3}.design.K;
            tie = lab.examples.encoder_ambiguity(K,0.15,0.5);
            certain = lab.examples.encoder_ambiguity(K,0.15,0);
            t.verifyEqual(tie.scores.estimate,[0;0.075],AbsTol=1e-12)
            t.verifyEqual(certain.scores.estimate,[0.15;0.15],AbsTol=1e-12)
            t.verifyEqual(certain.scores.mse,[0;0],AbsTol=1e-12)
        end
    end
end
