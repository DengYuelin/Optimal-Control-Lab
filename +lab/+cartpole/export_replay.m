function export_replay(outputDir)
    % EXPORT_REPLAY   Generate a still and a silent 2x replay from saved data.
    % Run run_experiments first. No new trajectory or noise is generated.
    narginchk(1,1)
    run = load(fullfile(outputDir,'replay.mat'));
    options = run.replay;
    options.visible = 'off';
    options.time = 5.4;
    [fig,rgb] = lab.cartpole.play_cartpole(run.Xdemo,run.Udemo,run.dt,run.obj_real,options);
    imwrite(rgb,fullfile(outputDir,'swing_up.png'));
    delete(fig)
    options = rmfield(options,'time');
    options.filename = fullfile(outputDir,'swing_up.mp4');
    lab.cartpole.play_cartpole(run.Xdemo,run.Udemo,run.dt,run.obj_real,options);
end
