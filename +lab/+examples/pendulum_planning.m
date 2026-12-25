function results = pendulum_planning()
    % PENDULUM_PLANNING   Reach the top without a prescribed swing.
    % Both methods start with the same zero torque and the same cost.
    obj = lab.systems.pendulum();
    p = lab.problem_setup(obj,[0;0],60,diag([5 1]),0.5,diag([300 30]));
    p.Xref(1,:) = pi;

    U0 = zeros(size(p.Uref));
    methods = ["iLQR";"DDP"];
    values = zeros(2,6);
    results.problem = p;
    for i = 1:2
        plan = lab.control.trajectory(p,U0,methods(i),80);
        results.(methods(i)) = plan;
        values(i,:) = [plan.J abs(plan.X(1,end)-pi) abs(plan.X(2,end)) ...
            max(abs(plan.U)) numel(plan.info.alpha) plan.info.attempts];
    end
    results.scores = [table(methods,'VariableNames',{'method'}) ...
        array2table(values,'VariableNames',{'J','angleError','speedError',...
                                            'peakTorque','accepted','attempts'})];
end
