function [xdot,A,B] = dynamics_ct(x,u,obj)
    % DYNAMICS_CT   Same mechanics, with the parameters passed by the caller.
    % Keep this original function name for the separate plant interface.
    if nargout == 1
        xdot = lab.cartpole.cartpole_ct(x,u,obj);
    else
        [xdot,A,B] = lab.cartpole.cartpole_ct(x,u,obj);
    end
end
