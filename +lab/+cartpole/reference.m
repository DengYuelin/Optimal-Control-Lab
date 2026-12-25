function p = reference()
    % REFERENCE   Shared design data. Keep the plant out of the planner.
    [obj_simu,dt,T] = lab.cartpole.nominal_model();
    xgoal = [0;pi;0;0];
    [Xref,Uref] = lab.cartpole.generate_ref_traj(zeros(4,1),obj_simu,xgoal,dt,T);
    p = struct('obj_simu',obj_simu,'dt',dt,'T',T,'tseq',0:dt:T,...
        'Xref',Xref,'Uref',Uref,'maxiter',5,'rounds',4);
end
