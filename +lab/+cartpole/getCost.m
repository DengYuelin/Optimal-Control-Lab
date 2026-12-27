function J = getCost(X, U, Q, R, N, Xd, Qf)
    % getCost   Score one trajectory, including its last state exactly once.
    % As in the original five-argument call, the default target is zero.
    % For swing-up pass the SAME Xd = Xref for every candidate and trial.
    if nargin < 6, Xd = zeros(size(X)); end
    if nargin < 7, Qf = Q; end
    if size(X,1) == N && size(X,2) ~= N, X = X'; end
    if size(Xd,1) == N && size(Xd,2) ~= N, Xd = Xd'; end
    assert(isequal(size(X),[4 N]) && isequal(size(Xd),size(X)) && numel(U)==N-1,...
        'Use N state samples and N-1 forces.');
    % Each column is one time step. sum(e.*(Q*e)) forms e_k'*Q*e_k.
    e = X - Xd;
    J = 0.5*(sum(e(:,1:N-1).*(Q*e(:,1:N-1)),'all') ...
           + R*sum(U(:).^2) + e(:,N)'*Qf*e(:,N));
end
