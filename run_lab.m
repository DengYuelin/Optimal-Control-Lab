function results = run_lab(chapters,outputDir)
    % RUN_LAB   Run lessons from one chapter or original Chapter 1 demos.
    % Use string IDs from one chapter per call. Lesson j goes in results{j}.
    % results = run_lab(["1.1" "1.3"]);  % results{3} is the encoder lesson
    % results = run_lab("1." + string(8:12));  % cart-pole, including "1.10"
    % results = run_lab("1." + string(1:23),"results/chapter1"); % full chapter
    % cars = run_lab("2." + string(1:20),"results/chapter2"); % cars{10} is lesson "2.10"
    % sensors = run_lab("3." + string(1:4));  % raw measurements and odometry
    % poses = run_lab("3." + string(5:9));    % sensor fusion and localization
    % lap = run_lab("3." + string(10:14));    % map-free driving and lidar SLAM
    % plans = run_lab("3." + string(15:20));  % racing lines and static obstacles
    % traffic = run_lab("3." + string(21:24)); % tracking, following and passing
    % finish = run_lab("3." + string(25:26)); % diagnosis and autonomous racing
    % results = run_lab([3 4]);    % results{4}.scores contains iLQR and DDP
    % results = run_lab(1:8,tempname);  % export hidden figures to a folder
    % Unrequested entries stay empty. Numeric IDs 1:8 select the original
    % Chapter 1 experiments. With no arguments, run_lab runs all eight.
    arguments
        chapters (1,:) {mustBeNonempty} = 1:8
        outputDir (1,1) string = ""
    end
    if isstring(chapters) || ischar(chapters)
        requested = string(chapters);
        if all(startsWith(requested,"3."))
            lessons = {@chapter3_01,@chapter3_02,@chapter3_03,@chapter3_04,...
                       @chapter3_05,@chapter3_06,@chapter3_07,@chapter3_08,@chapter3_09,...
                       @chapter3_10,@chapter3_11,@chapter3_12,@chapter3_13,@chapter3_14,...
                       @chapter3_15,@chapter3_16,@chapter3_17,@chapter3_18,@chapter3_19,@chapter3_20,...
                       @chapter3_21,@chapter3_22,@chapter3_23,@chapter3_24,...
                       @chapter3_25,@chapter3_26};
            ids = "3." + string(1:numel(lessons));
        elseif all(startsWith(requested,"2."))
            lessons = {@chapter2_01,@chapter2_02,@chapter2_03,@chapter2_04,...
                       @chapter2_05,@chapter2_06,@chapter2_07,@chapter2_08,...
                       @chapter2_09,@chapter2_10,@chapter2_11,@chapter2_12,...
                       @chapter2_13,@chapter2_14,@chapter2_15,@chapter2_16,...
                       @chapter2_17,@chapter2_18,@chapter2_19,@chapter2_20};
            ids = "2." + string(1:numel(lessons));
        else
            lessons = {@chapter1_01,@chapter1_02,@chapter1_03,@chapter1_04,...
                       @chapter1_05,@chapter1_06,@chapter1_07,@chapter1_08,...
                       @chapter1_09,@chapter1_10,@chapter1_11,@chapter1_12,...
                       @chapter1_13,@chapter1_14,@chapter1_15,@chapter1_16,...
                       @chapter1_17,@chapter1_18,@chapter1_19,@chapter1_20,...
                       @chapter1_21,@chapter1_22,@chapter1_23};
            ids = "1." + string(1:numel(lessons));
        end
        [found,chapters] = ismember(requested,ids);
        assert(all(found),'lab:Chapters',...
            'Select one chapter: 1.1 to 1.23, 2.1 to 2.20 or 3.1 to 3.26. Available here: %s.',strjoin(ids,', '))
    else
        lessons = {@chapter01,@chapter02,@chapter03,@chapter04,@chapter05,@chapter06,@chapter07,@chapter08};
        validateattributes(chapters,{'numeric'},{'integer','>=',1,'<=',numel(lessons)});
    end
    assert(numel(unique(chapters))==numel(chapters),'lab:Chapters','Choose each lesson once.')
    results = cell(size(lessons));
    export = strlength(outputDir)>0;
    visible = get(groot,'DefaultFigureVisible');
    if export
        if ~isfolder(outputDir), mkdir(outputDir); end
        visible = 'off';
    end
    for j = chapters
        name = func2str(lessons{j});
        fprintf('Running %s\n',name)
        [results{j},fig] = lessons{j}(visible);
        if export
            saveFigure(fig,fullfile(outputDir,name + ".png"))
        elseif strcmp(visible,'off')
            delete(fig)
        end
    end
end

function saveFigure(fig,file)
    release = onCleanup(@() delete(fig));
    exportgraphics(fig,file,'Resolution',160,'BackgroundColor',fig.Color)
end
