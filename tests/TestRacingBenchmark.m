classdef TestRacingBenchmark < matlab.unittest.TestCase
    % Offline integration checks for the packaged INI trials (original experiments 2.6–2.16).
    properties
        folder
    end
    methods (TestClassSetup)
        function prepare(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root))
            t.folder = fullfile(root,'data','RCA2','advanced');
            t.assertTrue(isfile(fullfile(t.folder,'traces.mat')))
        end
    end
    methods (Test)
        function trajectoryAndRecedingHorizon(t)
            a = lab.racing.benchmark(6,t.folder);
            b = lab.racing.benchmark(7,t.folder);
            t.verifySize(a.local.K,[2 5 15])
            t.verifyGreaterThan(norm(a.local.u-b.local.u),1e-4)
            t.verifyEqual(b.linear.info.iterations,1)
            t.verifyLessThan(b.local.info.after,b.local.info.before)
            t.verifyGreaterThan(norm(b.linear.u-b.local.u),1e-4)
            for seed = 2601:2603
                q = a.summary(a.summary.seed==seed,:);
                t.verifyEqual(sort(q.mode),["ilqg";"ilqr";"linear";"nmpc"])
                t.verifyTrue(all(q.status=="finished" & q.stop>=44))
                t.verifyEqual(q.iterations(q.solver=="offline"),[0;0])
            end
        end

        function deadlineAndFallback(t)
            r = lab.racing.benchmark(8,t.folder);
            a = r.pair.runs{2};
            k = 82+1;  % INI ticks start at zero.
            t.verifyEqual(find(a.late),k)
            t.verifyEqual([a.sent(k) a.brake(k)],[a.sent(k-1) a.brake(k-1)])
            t.verifyNotEqual([a.steer(k) a.acc(k)],[a.sent(k) a.brake(k)])
            f = r.failure;
            t.verifyEqual([f.sent(k) f.brake(k)],[f.sent(k-1) -1.5])
            % A late solve immediately after an invalid input must retain
            % the actual fallback, even though the warm start was cleared.
            c = lab.racing.race_log(t.folder,"consecutive");
            t.verifyEqual(c.iterations(k),0)
            t.verifyEqual(find(c.late),k+1)
            t.verifyEqual([c.sent(k:k+1) c.brake(k:k+1)],repmat([c.sent(k-1) -1.5],2,1))
            t.verifyEqual([c.sent(k+2) c.brake(k+2)],[c.steer(k+2) c.acc(k+2)])
        end

        function gripAndContour(t)
            a = lab.racing.benchmark(9,t.folder);
            b = lab.racing.benchmark(10,t.folder);
            t.verifyEqual(a.normal(:,[1 3]),b.low(:,[1 3]),AbsTol=1e-10)
            t.verifyLessThan(min(b.low(:,2)),min(a.normal(:,2)))
            q = b.summary;
            t.verifyEqual(q.nominal(q.mode=="unchanged"),.75)
            t.verifyEqual(q.nominal(q.mode=="speed"),.44)
            t.verifyLessThan(q.speedRms(q.mode=="speed"),q.speedRms(q.mode=="oldplan"))
            c = lab.racing.benchmark(11,t.folder);
            t.verifyLessThan(c.local.info.after,c.local.info.before)
            hit = c.summary.id=="hidden_fixed_2901";
            t.verifyEqual(c.summary.status(hit),"contact")
            t.verifyTrue(isnan(c.summary.valid(hit)))
        end

        function heldOutPrediction(t)
            r = lab.racing.benchmark(12,t.folder);
            p = r.prediction;
            t.verifyEqual(p.heldout,"history_validation")
            a = lab.racing.race_log(t.folder,p.heldout);
            t.verifyEqual(p.samples,nnz(a.vh(1:end-1)>.9 & diff(a.t)>.039 & ~a.late(1:end-1)))
            t.verifyEqual(r.quality{:,:},[p.yawBase p.accelBase;p.yawGP p.accelGP],AbsTol=1e-5)
            t.verifyLessThan(r.quality{2,:},r.quality{1,:})
            t.verifyTrue(all(r.sigma>0 & r.sigma<=1))
            t.verifyTrue(all(r.pair.runs{1}.iterations==0))
            t.verifyTrue(any(r.pair.runs{2}.iterations>0))
        end

        function terminalAndAblations(t)
            a = lab.racing.benchmark(13,t.folder);
            b = lab.racing.benchmark(14,t.folder);
            source = lab.racing.race_log(t.folder,"history_source");
            t.verifyEqual(a.memory([1 end],6),[source.t(end);0],AbsTol=1e-8)
            t.verifyEqual(a.memory(end,1),a.pair.route(end,1),AbsTol=1e-8)
            t.verifyGreaterThan(norm(a.u-b.u),1e-5)
            q = b.summary;
            t.verifyTrue(all(q.entryS>0 & q.exitS>0 & q.bendS<q.valid))
            t.verifyEqual(q.bendS,q.entryS+q.exitS,AbsTol=1e-10)
            for j = 0:2
                row = q(q.round==j,:);
                t.verifyEqual(sort(row.mode),["base";"fusion";"gp";"lmpc"])
                t.verifyEqual(numel(unique(row.seed)),1)
                t.verifyEqual(row.history=="none",ismember(row.mode,["base","gp"]))
                for name = ["lmpc" "fusion"]
                    prev = row.history(row.mode==name);
                    if j==0
                        t.verifyEqual(prev,"history_source")
                    else
                        t.verifyTrue(any(q.id==prev & q.mode==name & q.round<j & q.status=="finished"))
                    end
                end
            end
        end

        function sacActions(t)
            r = lab.racing.benchmark(15,t.folder);
            t.verifyEqual(r.training.steps(end),1440000)
            t.verifyEqual(r.training.steps(find(r.training.selected,1,'last')),1368000)
            t.verifyEqual(sortrows([r.summary.mu r.summary.seed]),...
                [.60 1501;.60 1502;.75 1501;.75 1502])
            t.verifyTrue(all(r.summary.status=="finished"))
            % Replay both C++ action streams using only estimates and map curvature.
            file = fullfile(fileparts(t.folder),'policy','sac.txt');
            rows = readlines(file);
            t.assertEqual(rows(1),"OCL_SAC_1 64")
            w = @(i) double(single(sscanf(rows(i),'%f')))';
            for j = 1:2
                a = r.pair.runs{j}(1:end-1,:);
                s = a.sh+[0 .3 .6 1 1.6 2.4];
                road = lab.racing.opt_at(r.pair.route,s,true);
                z = [a.yh a.ph a.vh a.dh reshape(road(:,5),size(s))];
                z = (z-w(2))./w(3);
                for i = [6 8]
                    z = max(0,z*reshape(w(i),64,[])'+w(i+1));
                end
                z = z*reshape(w(10),4,[])'+w(11);
                u = w(4)+w(5).*tanh(z(:,1:2));
                t.verifyEqual(u,[a.steer a.acc],AbsTol=1e-5)
                t.verifyEqual(a.brake,min(6,max(-6,a.acc)),AbsTol=1e-8)
            end
        end

        function matchedPracticeAndContact(t)
            [r,fig] = experiment2_16('off');
            t.addTeardown(@() close(fig))
            t.verifyEqual(r.folder,t.folder)
            modes = ["ilqg" "gpilqg" "mpc" "gpmpc" "mpcc" "gprace" "lmpc" "fusion" "sac"];
            for mu = [.53 .48]
                q = r.summary(r.summary.mu==mu,:);
                p = r.practice(r.practice.mu==mu,:);
                first = sortrows(q(q.stage=="first",:),'mode');
                post = sortrows(q(q.stage=="post",:),'mode');
                t.verifyEqual(first.mode,sort(modes(:)))
                t.verifyEqual(post.mode,first.mode)
                t.verifyEqual(post.seed,first.seed)
                t.verifyFalse(any(ismember(p.seed,first.seed)))
                t.verifyTrue(all(first.practice==0 & post.practice==1100))
                [ok,idx] = ismember(p.mode,post.mode);
                t.assertTrue(all(ok))
                t.verifyEqual(accumarray(idx,p.steps),post.practice)
                t.verifyEqual(isfinite(q.valid),q.status=="finished")
                t.verifyTrue(all(isnan(q.rmsCm(q.status=="contact"))))
                t.verifyEqual(first.status(first.mode=="sac"),"contact")
                t.verifyEqual(post.status(post.mode=="sac"),"finished")
            end
            % Recheck the two body poses bracketing a contact on the full map.
            car = lab.racing.scenario();
            [iy,ix] = find(car.wall);
            car.blocks = car.origin+car.cell*([ix iy]-.5);
            a = r.pair.runs{1};
            rear = [a.xCG a.yCG]-car.lr*[cos(a.yaw) sin(a.yaw)];
            t.verifyFalse(lab.racing.hitWall([rear(end-1,:) a.yaw(end-1)],car))
            t.verifyTrue(lab.racing.hitWall([rear(end,:) a.yaw(end)],car))
            % The crashed car stays on its last sample as the other car continues.
            [f,rgb] = lab.racing.replay_benchmark(r.pair,'off','',a.t(end)+.4);
            t.addTeardown(@() close(f))
            t.verifyEqual(size(rgb,3),3)
            t.verifyGreaterThan(max(rgb,[],'all'),min(rgb,[],'all'))
        end
    end
end
