function [summary,trials,history,b] = run_experiments(outputDir,nTrials)
    % RUN_EXPERIMENTS   The original known-noise benchmark, no open figures.
    % Optionally write the comparison, validation and replay to a new folder.
    if nargin<1, outputDir = ''; end
    if nargin<2, nTrials = 20; end
    p = lab.cartpole.reference();
    b = lab.cartpole.baseline(p,[],nTrials);
    summary = b.summary;
    trials = b.trials;
    history = b.history;
    if nargout==0, disp(summary); end
    if strlength(string(outputDir))==0, return; end
    if ~isfolder(outputDir), mkdir(outputDir); end
    writetable(summary,fullfile(outputDir,'summary.csv'));
    writetable(trials,fullfile(outputDir,'trials.csv'));
    writetable(b.sensorTrials,fullfile(outputDir,'sensors.csv'));
    writetable(b.validation,fullfile(outputDir,'validation.csv'));
    example = table(p.tseq',p.Xref(2,:)',b.open.X(2,:)',b.ilqr.X(2,:)',b.push.X(2,:)',...
        b.ilqg.X(2,:)',b.learned.X(2,:)',[b.ilqg.U NaN]',[b.learned.U NaN]',...
        'VariableNames',{'time','reference','open','ilqr','push','ilqg','gp','uIlqg','uGP'});
    writetable(example,fullfile(outputDir,'example.csv'));
    fig = lab.cartpole.plot_cartpole(p.tseq,p.Xref,b.open.X,b.ilqr.X,b.push.X,...
        b.raw.U,b.ekf.U,b.ilqg.X,b.ilqg.U,b.learned.X,b.learned.U,history,'off');
    closeFig = onCleanup(@() delete(fig));
    exportgraphics(fig,fullfile(outputDir,'experiments.png'),'Resolution',180,'BackgroundColor','white');
    % Keep names used by the original replay file.
    r = struct('Xdemo',b.demo.X,'Udemo',b.demo.U,'Zdemo',b.demo.Z,'Xestimate',b.demo.Xfbk,...
        'kick',b.demo.kick,'dt',p.dt,'obj_real',lab.cartpole.test_plant(),...
        'replay',b.replay,'demoNoise',b.demoNoise);
    save(fullfile(outputDir,'replay.mat'),'-struct','r');
end
