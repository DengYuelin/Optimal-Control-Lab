function results = run_lab(chapters,outputDir)
    % RUN_LAB   Run all seven lessons, or select chapters by number.
    % results = run_lab([3 4]);    % results{4}.scores contains iLQR and DDP
    % results = run_lab(1:7,tempname);  % export hidden figures to a folder
    % results{j} always denotes Chapter j. Unrequested entries stay empty.
    arguments
        chapters (1,:) double {mustBeInteger,mustBeInRange(chapters,1,7),mustBeNonempty} = 1:7
        outputDir (1,1) string = ""
    end
    assert(numel(unique(chapters))==numel(chapters),'lab:Chapters','Choose each chapter once.')
    lessons = {@chapter01,@chapter02,@chapter03,@chapter04,@chapter05,@chapter06,@chapter07};
    results = cell(size(lessons));
    export = strlength(outputDir)>0;
    visible = get(groot,'DefaultFigureVisible');
    if export
        if ~isfolder(outputDir), mkdir(outputDir); end
        visible = 'off';
    end
    for j = chapters
        fprintf('Chapter %d of 7\n',j)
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
