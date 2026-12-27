function ref = reference(T,h,m)
    % REFERENCE   Convert a fixed path and clock to desired poses and forces.
    % First four derivatives of progress vanish at each hover endpoint.
    H = round(T/h);
    assert(H>0 && abs(H*h-T)<1e-9,'Duration must be a multiple of h.')
    t = (0:H)*h;
    tau = t/T;                       % normalized time, not the control
    c = [70 -315 540 -420 126 zeros(1,5)];
    s = polyval(c,tau);
    d = zeros(4,H+1);
    for i = 1:4
        c = polyder(c)/T;
        d(i,:) = polyval(c,tau);
    end
    d(:,[1 end]) = 0;
    [p,p1,p2,p3,p4] = lab.flight.path(s);
    ds = d(1,:); d2s = d(2,:); d3s = d(3,:); d4s = d(4,:);
    vel = p1.*ds;
    acc = p2.*ds.^2+p1.*d2s;
    jerk = p3.*ds.^3+3*p2.*ds.*d2s+p1.*d3s;
    snap = p4.*ds.^4+6*p3.*ds.^2.*d2s+p2.*(3*d2s.^2+4*ds.*d3s)+p1.*d4s;

    % Thrust fixes b3. Heading along world x fixes yaw to zero.
    specific = acc+[0;0;m.g];
    assert(all(specific(3,:)>0),'The prescribed upright branch needs positive vertical thrust.')
    [b3,db3,d2b3] = unit(specific,jerk,snap);
    ey = repmat([0;1;0],1,H+1);
    [b1,db1,d2b1] = unit(cross(ey,b3),cross(ey,db3),cross(ey,d2b3));
    b2 = cross(b3,b1);
    db2 = cross(db3,b1)+cross(b3,db1);
    d2b2 = cross(d2b3,b1)+2*cross(db3,db1)+cross(b3,d2b1);
    q = [1+b1(1,:)+b2(2,:)+b3(3,:);b2(3,:)-b3(2,:);...
        b3(1,:)-b1(3,:);b1(2,:)-b2(1,:)];
    q = q./vecnorm(q);
    % vee(skew(R' Rdot)) and vee(skew(R' Rddot)).
    skew = @(x,y,z) 0.5*[dot(b3,y)-dot(b2,z);dot(b1,z)-dot(b3,x);dot(b2,x)-dot(b1,y)];
    omega = skew(db1,db2,db3);
    alpha = skew(d2b1,d2b2,d2b3);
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
