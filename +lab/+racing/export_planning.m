function export_planning(group)
    % EXPORT_PLANNING   Export launch-frame plans only. No world poses or obstacles.
    % lab.racing.export_planning(); % then bash racing/planning/run.sh
    arguments
        group (1,1) string {mustBeMember(group,["all","lines","detours"])} = "all"
    end
    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    folder = fullfile(root,'results','planning');
    if ~isfolder(folder), mkdir(folder); end
    for name = ["lines","detours"]
        if group~="all" && group~=name, continue; end
        batch = lab.racing.plan_cases(name);
        assert(~isempty(batch.cases),'lab:PlanningStop','No accepted pair. Brake and check search status.')
        payload = cell(numel(batch.cases),1);
        for j = 1:numel(batch.cases)
            trial = batch.cases(j);
            t = trial.tracker;
            p = t.p;
            payload{j} = struct('id',trial.id,'delay',trial.delay,'speed',trial.initial,...
                'pose',t.initial,'path',[p.s p.xy],'schedule',t.schedule,'v',t.v,...
                'pi',p.pi,'lr',p.lr,'dt',p.dt,'Ts',p.Ts,'steer',p.steer,'accel',p.accel);
        end
        file = fullfile(folder,name+".json");
        fid = fopen(file,'w');
        assert(fid>=0,'lab:PlanningFile','Cannot open %s',file)
        cleanup = onCleanup(@() fclose(fid));
        fprintf(fid,'%s\n',jsonencode(payload));
        clear cleanup
        fprintf('Wrote %s, %d trials.\n',file,numel(payload))
    end
end
