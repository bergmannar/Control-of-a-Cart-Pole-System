function x_next = integrate_pendcart(x, u, Ts)
    % Number of steps to simulate with Forward Euler, for better accuracy
    nSteps = 10;
    dt = Ts/nSteps;  % Smaller time step for Euler integration

    for i = 1:nSteps
        % Calculate the derivative using the pendcart function
        dx = pendcart(x, u);
        
        % Forward Euler step
        x = x + dx * dt;
    end
    
    % Output the updated state
    x_next = x;
end