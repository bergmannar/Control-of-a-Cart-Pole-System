function [cineq, ceq] = myEqConFunction(state)
    % Extract the predicted states at the end of the horizon
    predictedStates = state.Xopt(:, end);

    % No inequality constraint
    cineq = [];

    % Equality constraint to force states to zero (origin)
    ceq = predictedStates - 0;
end