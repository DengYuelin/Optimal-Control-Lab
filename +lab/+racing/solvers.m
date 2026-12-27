function r = solvers(folder,ids,labels)
    % SOLVERS   Read the deployment scores and the two selected INI logs.
    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    if strlength(folder)==0, folder = fullfile(root,'data','RCA2','solvers'); end
    r.folder = folder;
    r.trials = readtable(fullfile(folder,'summary.csv'),'TextType','string');
    r.pair.route = readmatrix(fullfile(root,'data','RCA2','advanced','section.csv'));
    [found,index] = ismember(ids,r.trials.id);
    assert(all(found),'Missing INI trial. Run bash racing/solvers/run.sh first.')
    r.pair.status = r.trials.status(index)';
    r.pair.labels = labels;
    for k = 1:2
        row = r.trials(index(k),:);
        a = readtable(fullfile(folder,ids(k)+".csv"),'TextType','string');
        assert(height(a)==row.steps+1 && a.t(1)==0 && all(diff(a.t)>0))
        assert(all(isfinite(a{:,1:end-1}),'all') && a.exitcode(end)=="terminal")
        assert(all(abs(a.brake)<=6 & a.sent>=-.466 & a.sent<=.434))
        assert(max(abs(a.total-a.feedback-a.prep))<1e-6 && sum(a.late)==row.late)
        r.pair.runs{k} = a;
    end
end
