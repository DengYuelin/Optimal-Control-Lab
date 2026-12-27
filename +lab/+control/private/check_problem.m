function check_problem(A,B,Q,R,Qf,H)
    % CHECK_PROBLEM   Allow a constant matrix or one page for each command.
    validateattributes(H,{'double'},{'scalar','positive','integer','finite'});
    nx = size(A,1);
    nu = size(B,2);
    matrices = {A,B,Q,R,Qf};
    dims = [nx nx; nx nu; nx nx; nu nu; nx nx];
    names = {'A','B','Q','R','Qf'};
    for i = 1:5
        M = matrices{i};
        validateattributes(M,{'double'},{'nonempty','real','finite'},'',names{i});
        assert(ndims(M)<=3 && isequal([size(M,1) size(M,2)],dims(i,:)) && ...
            (size(M,3)==1 || (i<5 && size(M,3)==H)),...
            'lab:Dimension','Check the size and number of pages of %s.',names{i});
        if i<3, continue; end
        for k = 1:size(M,3)
            W = M(:,:,k);
            tol = 1e-12*max(1,norm(W,'fro'));
            assert(norm(W-W','fro')<=tol,'lab:Weight','%s must be symmetric.',names{i});
            if i==4
                [~,flag] = chol(W);
                assert(flag==0,'lab:Weight','R must be positive definite.');
            else
                assert(min(eig((W+W')/2))>=-tol,'lab:Weight',...
                    '%s must be positive semidefinite.',names{i});
            end
        end
    end
end
