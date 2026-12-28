function [row,err] = fusion_score(name,out,ref)
    % FUSION_SCORE   Evaluate the published EKF outputs on the 2.20 decision clock.
    d = out.x(:,1:3)-ref.pose;
    err.position = hypot(d(:,1),d(:,2));
    err.yaw = atan2(sin(d(:,3)),cos(d(:,3)));
    ids = ref.control;
    rmsPositionCm = 100*sqrt(mean(err.position(ids).^2));
    peakPositionCm = 100*max(err.position(ids));
    rmsYawDeg = rad2deg(sqrt(mean(err.yaw(ids).^2)));
    rejected = nnz(out.received & ~out.accepted);
    extraSteps = sum(out.extraSteps);
    row = table(name,rmsPositionCm,peakPositionCm,rmsYawDeg,rejected,extraSteps);
end
