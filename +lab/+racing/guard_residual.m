function out = guard_residual(folder,route)
    % GUARD_RESIDUAL   Fit and verify the optional action correction in 2.18.
    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    data = fullfile(root,'data','RCA2');
    if nargin<1, folder = fullfile(data,'guard'); end
    if nargin<2, route = readmatrix(fullfile(data,'advanced','lap.csv')); end
    loadTable = @(id) readtable(fullfile(folder,id+".csv"),'TextType','string');
    out.summary = loadTable("delta");
    assert(isequal(out.summary.id,["cold0";"cold1";"residual0";"residual1"]),...
        "Unexpected residual trial ordering.")
    out.train = loadTable("deltaFit");
    out.weights = readmatrix(fullfile(folder,'deltaWeights.csv'));
    a = loadTable("deltaTrain");
    a = a(1:end-1,:);
    u = [a.steer a.acc];
    y = readmatrix(fullfile(folder,'deltaTeacher.csv')) - u;
    X = features(route,a,u);
    out.fit = (X'*X+diag([0 ones(1,12)]))\(X'*y);
    out.runs = cell(1,height(out.summary));
    out.maxError = zeros(2,2);
    for j = 1:numel(out.runs)
        a = loadTable(out.summary.id(j));
        a.late = double(a.measured==1 | a.forced==1);
        out.runs{j} = a;
        if out.summary.policy(j)=="residual"
            b = a(1:end-1,:);
            u = [b.baseSteer b.baseAcc];
            delta = features(route,b,u)*out.weights;
            request = min([.434 6],max([-.466 -6],u+min([.04 .8],max([-.04 -.8],delta))));
            out.maxError(j-2,:) = max(abs(request-[b.steer b.acc]),[],1);
        end
    end
    out.pair.lesson = "2.18";
    out.pair.runs = out.runs([1 3]);
    out.pair.labels = ["冷启动 MPC" "MPC + 动作修正"];
    out.pair.status = out.summary.status([1 3]);
    out.pair.route = route;
end

function X = features(route,a,u)
    s = a.sh + [0 .3 .6 1 1.6 2.4];
    road = lab.racing.opt_at(route,s(:),true);
    kappa = reshape(road(:,5),size(s));
    X = [ones(height(a),1) a.yh/.15 a.ph/.2 a.vh/3.5 a.dh/.45 kappa u./[.45 6]];
end
