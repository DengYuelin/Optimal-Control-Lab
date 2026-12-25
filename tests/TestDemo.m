classdef TestDemo < matlab.unittest.TestCase
    % Check the public script in an isolated workspace, including its plot.
    methods (Test)
        function runAllPanels(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(root));
            t.addTeardown(@set,groot,'DefaultFigureVisible',get(groot,'DefaultFigureVisible'));
            set(groot,'DefaultFigureVisible','off')
            [fig,logs] = runInWorkspace();
            t.addTeardown(@delete,fig);
            t.verifyEqual(string(fig.Visible),"off")
            t.verifyNumElements(findall(fig,'Type','axes'),6)
            t.verifyNumElements(logs,6)
            t.verifyEqual(logs(6).scores.J,[logs(6).runs.J]')
            t.verifyEqual(logs(6).runs(1).forceNoise,logs(5).runs(2).forceNoise)
        end
    end
end

function [window,logs] = runInWorkspace()
    runthis
    window = fig;
    logs = results;
end
