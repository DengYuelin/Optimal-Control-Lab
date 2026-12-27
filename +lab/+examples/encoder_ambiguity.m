function b = encoder_ambiguity(K,offset,probBias)
    % ENCODER_AMBIGUITY   Two explanations for one reading at rest.
    % The encoder adds offset at the origin, or reports a displaced cart
    % exactly. Both predict the same reading, so the prior stays unchanged.
    if nargin < 2, offset = 0.15; end
    if nargin < 3, probBias = 0.6; end
    validateattributes(K,{'double'},{'size',[1 2],'real','finite'});
    validateattributes(offset,{'double'},{'scalar','real','finite'});
    validateattributes(probBias,{'double'},{'scalar','real','finite','>=',0,'<=',1});

    position = [0;offset];
    posterior = [probBias;1-probBias];
    [~,modeIndex] = max(posterior); % Break ties in favor of the origin.
    method = ["MAP";"MMSE"];
    estimate = [position(modeIndex);position.'*posterior];
    force = -K(1)*estimate; % The same LQR gain, with velocity known to be zero.

    % Rows are decisions, columns are possible true positions.
    mse = (estimate-position.').^2*posterior;
    exactProbability = (estimate==position.')*posterior;
    scores = table(method,estimate,force,mse,exactProbability);
    scores.Properties.VariableUnits = {'','m','N','m^2',''};
    b = struct('position',position,'posterior',posterior,'reading',offset,'scores',scores);
end
