function r = race_label(r,experiment)
    % RACE_LABEL   Identify early experiments that do not use benchmark().
    r.experiment = experiment;
    r.lesson = lab.racing.experiment_lesson(experiment);
end
