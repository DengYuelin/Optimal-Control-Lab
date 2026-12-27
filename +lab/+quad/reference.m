function ref = reference(T,h,m)
    % REFERENCE   Convert a fixed path and clock to desired poses and forces.
    % First four derivatives of progress vanish at each hover endpoint.
    H = round(T/h);
    assert(H>0 && abs(H*h-T)<1e-9,'Duration must be a multiple of h.')
    t = (0:H)*h;
    u = t/T;
    c = [70 -315 540 -420 126 zeros(1,5)];
    s = polyval(c,u);
    d = zeros(4,H+1);
    for i = 1:4
        c = polyder(c)/T;
        d(i,:) = polyval(c,u);
    end
    d(:,[1 end]) = 0;
    [p,p1,p2,p3,p4] = lab.flight.path(s);
    a1 = d(1,:); a2 = d(2,:); a3 = d(3,:); a4 = d(4,:);
    vel = p1.*a1;
    acc = p2.*a1.^2+p1.*a2;
    jerk = p3.*a1.^3+3*p2.*a1.*a2+p1.*a3;
    snap = p4.*a1.^4+6*p3.*a1.^2.*a2+p2.*(3*a2.^2+4*a1.*a3)+p1.*a4;

    % Thrust fixes b3. Heading along world x fixes yaw to zero.
    specific = acc+[0;0;m.g];
    assert(all(specific(3,:)>0),'The prescribed upright branch needs positive vertical thrust.')
    [b3,v3,a3] = unit(specific,jerk,snap);
    ey = repmat([0;1;0],1,H+1);
    [b1,v1,a1] = unit(cross(ey,b3),cross(ey,v3),cross(ey,a3));
    b2 = cross(b3,b1);
    v2 = cross(v3,b1)+cross(b3,v1);
    a2 = cross(a3,b1)+2*cross(v3,v1)+cross(b3,a1);
    q = [1+b1(1,:)+b2(2,:)+b3(3,:);b2(3,:)-b3(2,:);...
        b3(1,:)-b1(3,:);b1(2,:)-b2(1,:)];
    q = q./vecnorm(q);
    % vee(skew(R' Rdot)) and vee(skew(R' Rddot)).
    skew = @(x,y,z) 0.5*[dot(b3,y)-dot(b2,z);dot(b1,z)-dot(b3,x);dot(b2,x)-dot(b1,y)];
    omega = skew(v1,v2,v3);
    alpha = skew(a1,a2,a3);
    torque = m.inertia.*alpha+cross(omega,m.inertia.*omega);
    U = m.mix\[m.mass*vecnorm(specific);torque];
    ref = struct('t',t,'h',h,'s',s,'X',[p;q;vel;omega],'U',U(:,1:H),...
        'tilt',atan2(vecnorm(specific(1:2,:)),specific(3,:)),...
        'acc',acc,'alpha',alpha);
end

function [b,v,a] = unit(x,xd,xdd)
    n = vecnorm(x);
    b = x./n;
    nd = dot(b,xd);
    v = (xd-b.*nd)./n;
    ndd = dot(v,xd)+dot(b,xdd);
    a = (xdd-2*v.*nd-b.*ndd)./n;
end
