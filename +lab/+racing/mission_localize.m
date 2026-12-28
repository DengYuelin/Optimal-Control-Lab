function [pose,fit,accepted] = mission_localize(road,seed,scan)
    % MISSION_LOCALIZE   Wheel/gyro prediction, point-to-line correction on the frozen map.
    rho = scan.range;
    rho(rho>6) = NaN;
    [q,a] = lab.racing.icp_match(road.cloud,seed,scan.angle,rho);
    fit = a.rms;
    delta = q-seed;
    accepted = a.ok && a.n>=24 && norm(delta(1:2))<.20 && abs(delta(3))<.12;
    pose = seed;
    if ~accepted, return; end
    G = a.normalGram;
    pose = seed+[delta(1:2)*(G/(G+.10*eye(2))) .45*delta(3)];
end
