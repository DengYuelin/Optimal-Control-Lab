function [report,history] = incident_audit(r)
    % INCIDENT_AUDIT   Trace both frozen 2.20 cases from request to wheel and yaw.
    % This scorer sees truth after each run. No truth is sent to the policy.
    assert(r.lesson==20,'lab:Lesson','Pass chapter2_20 results.')
    rows = cell(2,1);
    history = cell(2,1);
    for i = 1:2
        a = r.pair.runs{i};
        delay = r.boundary.delay(i);
        % The last row is a state only. Drop incomplete intervals for yaw.
        k = (1:height(a)-1)';
        assert(all(abs(a.t(k)-.04*(k-1))<1e-7),'lab:Clock','Unexpected request times.')
        request = [a.steer(k),a.acc(k)];
        limited = min([.434 6],max([-.466 -6],request));
        accepted = zeros(1,2);
        queue = zeros(delay+numel(k),2);
        for j = k'
            if ~a.late(j), accepted = limited(j,:); end
            queue(j+delay,:) = accepted;
        end
        applied = [a.sent(k),a.brake(k)];
        gap = abs(queue(k,:)-applied);
        assert(all(gap<1e-7,'all'),'lab:Queue','Commands disagree with the latency model.')
        complete = abs(diff(a.t)-.04)<1e-7;
        yaw = diff(unwrap(a.yaw))./diff(a.t);
        geometric = a.v(k).*tan(a.wheel(k))/.256;
        history{i} = table(a.t(k),a.s(k),a.yh(k)-a.ey(k),request(:,1),applied(:,1),...
            a.wheel(k),geometric,yaw,complete,'VariableNames',{'time','station','obsError',...
            'request','sent','wheel','kinematicRate','yawRate','fullStep'});
        % Compare the same stations, regardless of the time to reach them.
        ix = complete & a.s(k)>=43 & a.s(k)<44.8;
        assert(any(ix),'lab:Segment','The frozen approach must be present.')
        rows{i} = table(r.boundary.status(i),numel(k),nnz(a.late(k)),max(a.us(k)),...
            max(gap,[],'all'),mean(a.yh(k)-a.ey(k)),nnz(ix),...
            rms(geometric(ix)-yaw(ix)),rms(applied(ix,1)-a.wheel(ix)),...
            'VariableNames',{'status','ticks','late','maxUs','queueError','meanObsErrorM',...
            'bendTicks','yawResidualRadPerS','wheelGapRad'});
    end
    report = vertcat(rows{:});
end
