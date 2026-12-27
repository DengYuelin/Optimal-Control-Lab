function [fig,ax,color] = lesson_figure(visible,heading,panels)
    % LESSON_FIGURE   A common two-row layout for the Chapter 1 experiments.
    cols = numel(panels)/2;
    fig = figure('Name',"Optimal Control Lab | "+heading,'NumberTitle','off',...
        'Color','w','Visible',visible,'Position',[35 45 690+175*cols 680]);
    layout = tiledlayout(fig,2,cols,'TileSpacing','compact','Padding','compact');
    navy = [0.09 0.20 0.30];
    color = [0.76 0.27 0.12; 0.00 0.44 0.41; navy; 0.38 0.36 0.67];
    title(layout,heading,'FontName','Arial','Color',navy,'FontSize',16)
    ax = gobjects(1,numel(panels));
    for i = 1:numel(panels)
        a = nexttile(layout);
        ax(i) = a;
        hold(a,'on')
        set(a,'FontName','Arial','FontSize',10,'Box','off','TickDir','out',...
            'XColor',navy,'YColor',navy,'YGrid','on','GridAlpha',0.13,...
            'ColorOrder',color,'Color','w','Layer','top')
        title(a,panels(i),'Color',navy,'FontSize',12)
    end
end
