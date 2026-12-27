function [deltaCmd,parts] = track_step(schedule,s,ey,epsi,wheel,p)
    % TRACK_STEP   Match progress, interpolate the offline table, limit the command.
    % The schedule stores LQR gains for the uRef - K*e law. Subtract K*e once.
    % Rows are [s, deltaRef, deltaFF, Ky, Kpsi, Kdelta].
    % Uniform station spacing in the exported table. Clamp outside its ends.
    z = (s-schedule(1,1))/(schedule(2,1)-schedule(1,1));
    j = min(size(schedule,1)-1,max(1,1+floor(z)));
    f = min(1,max(0,(s-schedule(j,1))/(schedule(j+1,1)-schedule(j,1))));
    row = schedule(j,:) + f*(schedule(j+1,:)-schedule(j,:));
    parts = [row(3) -row(4)*ey -row(5)*epsi -row(6)*(wheel-row(2))];
    deltaCmd = min(p.steer(2),max(p.steer(1),sum(parts)));
end
