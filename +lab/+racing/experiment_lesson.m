function lesson = experiment_lesson(experiment)
    % EXPERIMENT_LESSON   Map an original racing experiment to its primary lesson.
    % Experiment 1 also supplies the port check in 2.2. Two pairs of original
    % experiments now share one lesson each. Never invert this map by subtraction.
    syllabus = [1 3 4 5 6 7 8 11 13 13 14 15 16 16 17 19];
    validateattributes(experiment,{'numeric'},{'integer','>=',1,'<=',numel(syllabus)})
    lesson = syllabus(experiment);
end
