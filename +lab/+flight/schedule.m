function s = schedule(t,T)
    % SCHEDULE   Quintic time law with zero endpoint speeds and accelerations.
    b = max(0,min(1,t/T));
    s = b.^3.*(10-15*b+6*b.^2);
end
