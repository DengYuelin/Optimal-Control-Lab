function [results,fig,design,cases] = chapter01(visible)
    % CHAPTER01   The six double-integrator experiments in one figure.
    if nargin<1, visible=get(groot,'DefaultFigureVisible'); end
    [cases,design] = lab.examples.double_integrator();
    results = cases;
    for j = 1:numel(cases)
        [runs,scores] = lab.compare(cases(j).problem,cases(j).policies,748);
        results(j).runs = runs;
        results(j).scores = scores;
    end
    fig = lab.plot_results(results,visible);
end
