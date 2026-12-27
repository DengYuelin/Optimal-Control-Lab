function d = diagnose(a,c)
    % DIAGNOSE   Chapter review. Separate nominal forecasts from execution.
    % Replay every logged transition at its own initial state, without wind.
    model = c;
    model.wind = 0;
    predicted = lab.flight.fly_step(a.X(:,1:end-1),a.U,model);
    % Diagnostic column k belongs to command U(:,k) and state X(:,k+1).
    d.error = a.X(:,2:end)-predicted;
    d.accelerationResidual = d.error(4:6,:)/c.dt;
    [~,d.predictedDistance] = lab.flight.project(predicted(1:3,:));
    d.actualDistance = a.distance(2:end);
    d.breach = find(d.actualDistance>c.radius,1);
    d.time = a.t(2:end);
    horizons = [7;10;13];
    maxDistance = zeros(3,1);
    emptySets = zeros(3,1);
    for i = 1:3
        variant = c;
        variant.H = horizons(i);
        if c.H==variant.H
            b = a;
        else
            b = lab.flight.run(variant);
        end
        maxDistance(i) = b.peak;
        emptySets(i) = b.empty;
    end
    d.horizons = table(horizons,maxDistance,emptySets);
end
