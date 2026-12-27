function [s,d] = project(p)
    % PROJECT   Nearest point on the given curve, including both endpoints.
    % Coarse search then safeguarded Newton refinement for each column.
    grid = linspace(0,1,61);
    r = lab.flight.path(grid);
    [~,index] = min(sum(r.^2,1)'-2*r'*p,[],1);
    s = grid(index);
    for k = 1:4
        [r,t,b] = lab.flight.path(s);
        step = sum((r-p).*t,1)./max(1,sum(t.^2+(r-p).*b,1));
        trial = min(1,max(0,s-step));
        better = sum((lab.flight.path(trial)-p).^2,1)<sum((r-p).^2,1);
        s(better) = trial(better);
    end
    d = vecnorm(lab.flight.path(s)-p);
end
