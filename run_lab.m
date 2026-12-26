function results = run_lab(chapters,outputDir)
    % RUN_LAB   Run all eight lessons, or select chapters by number.
    % results = run_lab([3 4]);    % results{4}.scores contains iLQR and DDP
    % results = run_lab(1:8,tempname);  % export hidden figures to a folder
    % results{j} always denotes Chapter j. Unrequested entries stay empty.
    arguments
        chapters (1,:) double {mustBeMember(chapters,1:8),mustBeNonempty} = 1:8
        outputDir (1,1) string = ""
    end
    assert(numel(unique(chapters))==numel(chapters),'lab:Chapters','Choose each chapter once.')
    lessons = {@chapter01,@chapter02,@chapter03,@chapter04,@chapter05,@chapter06,@chapter07,@chapter08};
    results = cell(size(lessons));
    export = strlength(outputDir)>0;
    visible = get(groot,'DefaultFigureVisible');
    if export
        if ~isfolder(outputDir), mkdir(outputDir); end
        visible = 'off';
    end
    for j = chapters
        fprintf('Chapter %d of %d\n',j,numel(lessons))
        [results{j},fig] = lessons{j}(visible);
        if export
            saveFigure(fig,fullfile(outputDir,sprintf('chapter%02d.png',j)))
        elseif strcmp(visible,'off')
            delete(fig)
        end
    end
end

function saveFigure(fig,file)
    release = onCleanup(@() delete(fig));
    exportgraphics(fig,file,'Resolution',160,'BackgroundColor','white')
end
