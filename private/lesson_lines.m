function lines = lesson_lines(ax,t,rows,labels,units)
    % LESSON_LINES   H commands are held over H intervals. States have H+1 samples.
    styles = {'--','-',':','-.'};
    colors = ax.ColorOrder;
    lines = gobjects(size(rows,1),1);
    for i = 1:size(rows,1)
        y = rows(i,:);
        if numel(y)==numel(t)-1
            h = stairs(ax,t,[y y(end)]);
        else
            h = plot(ax,t,y);
        end
        set(h,'LineStyle',styles{i},'Color',colors(i,:),'LineWidth',1.65)
        lines(i) = h;
    end
    xlim(ax,t([1 end]))
    ylim(ax,'padded')
    xlabel(ax,'Time (s)')
    ylabel(ax,units)
    legend(ax,labels,'Location','southoutside','Orientation','horizontal',...
        'Box','off','FontSize',9,'AutoUpdate','off')
end
