function reason = route_check(packet,nowS,mapId,version)
    % ROUTE_CHECK   Validate a plan at handoff before changing the active reference.
    % A first failure explains rejection. A passing packet still needs collision
    % checking on the current map and tracking tests with the actual actuator.
    arguments
        packet (1,1) struct
        nowS (1,1) double {mustBeFinite,mustBeNonnegative} = 0
        mapId (1,1) double {mustBeInteger,mustBePositive} = 1
        version (1,1) double {mustBeInteger,mustBePositive} = 1
    end
    reason = "invalid";
    fields = {'rows','closed','mapId','version','direction','issued','until','mu','cap'};
    if ~all(isfield(packet,fields)), return; end
    for k = 2:numel(fields)
        a = packet.(fields{k});
        if ~((isnumeric(a) || islogical(a)) && isscalar(a) && isreal(a) && isfinite(a)), return; end
    end
    a = packet.rows;
    if ~isnumeric(a) || ~isreal(a) || ~ismatrix(a) || size(a,2)~=11 || size(a,1)<3 || ...
            ~all(isfinite(a),'all') || ~ismember(packet.closed,[0 1]) || packet.mu<=0 || packet.cap<=0
        return
    end
    if any(a(:,8:9)~=0,'all'), reason = "offset"; return; end
    if packet.mapId~=mapId || packet.version~=version, reason = "version"; return; end
    if nowS<packet.issued || nowS>=packet.until, reason = "expired"; return; end
    ds = diff(a(:,1));
    d = diff(a(:,2:3));
    if a(1,1)~=0 || any(ds<=1e-6) || any(abs(vecnorm(d,2,2)-ds)>1e-7)
        reason = "station"; return
    end
    if packet.direction~=1 || any(sum([cos(a(1:end-1,4)) sin(a(1:end-1,4))].*d,2)<=0)
        reason = "direction"; return
    end
    if packet.closed
        seam = a(end,:)-a(1,:);
        seam(4) = atan2(sin(seam(4)),cos(seam(4)));
        if any(abs(seam(2:end))>1e-7), reason = "seam"; return; end
    end
    p = lab.racing.sim1_parameters();
    if any(a(:,6:7)<=p.width/2,'all'), reason = "width"; return; end
    if any(abs(a(:,11)-atan(p.L*a(:,5)))>1e-7) || ...
            any(a(:,11)<p.steer(1) | a(:,11)>p.steer(2))
        reason = "steering"; return
    end
    v = a(:,10);
    bounds = lab.racing.speed_envelope(ds,a(1:end-packet.closed,5),packet.mu,packet.cap,.76,packet.closed);
    acc = diff(v.^2)./(2*ds);
    if any(v<0) || any(v(1:numel(bounds.v))>bounds.point+1e-7) || ...
            any(acc>bounds.drive+1e-7 | acc< -bounds.brake-1e-7)
        reason = "speed"; return
    end
    reason = "ok";
end
