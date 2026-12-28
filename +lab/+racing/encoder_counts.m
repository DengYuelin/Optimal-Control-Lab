function [counts,omegaMeasured] = encoder_counts(t,omega,countsPerTurn)
    % ENCODER_COUNTS   Quantize total rotation, then difference past counts.
    % Input rad/s at t(j) is held until t(j+1). No past interval at row 1.
    arguments
        t (:,1) double {mustBeFinite,mustBeReal}
        omega (:,1) double {mustBeFinite,mustBeReal}
        countsPerTurn (1,1) double {mustBePositive,mustBeInteger}
    end
    h = diff(t);
    assert(numel(t)>=2 && numel(t)==numel(omega) && all(h>0),...
        'lab:EncoderClock','Expected matching samples with strictly increasing time.')
    step = 2*pi/countsPerTurn;
    counts = round([0;cumsum(h.*omega(1:end-1))]/step);
    omegaMeasured = [NaN;step*diff(counts)./h];
end
