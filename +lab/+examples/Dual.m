classdef Dual
    % DUAL   Scalar forward-mode AD for the pendulum step in lesson 1.6.
    % Each scalar carries a row of derivatives with respect to the seeds.
    % Only the arithmetic and sine operations used in the step are needed.
    properties (SetAccess=private)
        value
        tangent
    end
    methods
        function z = Dual(value,tangent)
            if nargin==0, return; end
            z.value = value;
            z.tangent = tangent;
        end

        function z = plus(x,y)
            [a,da] = parts(x);
            [b,db] = parts(y);
            z = lab.examples.Dual(a+b,da+db);
        end

        function z = minus(x,y)
            [a,da] = parts(x);
            [b,db] = parts(y);
            z = lab.examples.Dual(a-b,da-db);
        end

        function z = mtimes(x,y)
            [a,da] = parts(x);
            [b,db] = parts(y);
            z = lab.examples.Dual(a*b,b*da+a*db);
        end

        function z = mrdivide(x,y)
            [a,da] = parts(x);
            [b,db] = parts(y);
            z = lab.examples.Dual(a/b,(da-(a/b)*db)/b);
        end

        function z = sin(x)
            z = lab.examples.Dual(sin(x.value),cos(x.value)*x.tangent);
        end
    end
end

function [a,da] = parts(x)
    if isa(x,'lab.examples.Dual')
        a = x.value;
        da = x.tangent;
    else
        a = x;
        da = 0;   % The mass, time step and gravity are constants.
    end
end
