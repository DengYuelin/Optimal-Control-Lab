function fig = replay(r,options)
    % REPLAY   Show the recorded default run from a cart-pole lesson.
    % r = chapter1_12(); lab.cartpole.replay(r,struct('time',2.05))
    % Time runs from the beginning of the selected clip.
    if nargin<2, options = struct; end
    clip = r.replay;
    run = clip.trace;
    options.title = clip.title;
    if isfield(clip,'push'), options.disturbance = clip.push; end
    if isfield(run,'kick'), options.processKick = run.kick; end
    if isfield(run,'Z') && ~isequal(run.Z,run.X), options.Z = run.Z; end
    fig = lab.cartpole.play_cartpole(run.X,run.U,clip.dt,clip.plant,options);
end
