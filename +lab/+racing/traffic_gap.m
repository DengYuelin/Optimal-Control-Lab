function gap = traffic_gap(ego,leader)
    % TRAFFIC_GAP   Signed SAT clearance between simultaneous rear-axle poses.
    % Project both rectangles onto all four face normals. Positive separation
    % is a lower bound on Euclidean clearance. Zero counts as contact.
    p = lab.racing.sim1_parameters();
    a = [cos(ego(:,3)) sin(ego(:,3))];
    b = [cos(leader(:,3)) sin(leader(:,3))];
    delta = leader(:,1:2)-ego(:,1:2)+p.lr*(b-a);
    c = abs(sum(a.*b,2));
    h = abs(a(:,1).*b(:,2)-a(:,2).*b(:,1));
    u = max(abs(sum(delta.*a,2)),abs(sum(delta.*b,2)));
    v = max(abs(delta(:,1).*a(:,2)-delta(:,2).*a(:,1)),...
            abs(delta(:,1).*b(:,2)-delta(:,2).*b(:,1)));
    gap = max(u-((1+c)*p.length+h*p.width)/2,...
              v-((1+c)*p.width+h*p.length)/2);
end
