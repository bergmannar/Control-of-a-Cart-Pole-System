 % @authors Niklas Schmid, Ariel Bergmann


% Define initial state
u = 0;
x = 0;                  % Cart position
x_d = 0;                % Cart velocity
x_dd = 0;               % Cart acceleration
alpha = pi;             % Pendulum angle from upright (in radians)
alpha_d = 0;            % Angular velocity of the pendulum
alpha_dd = 0;           % Angular acceleration of the pendulum
x_ref = 0;
x_d_ref = 0;
dt = 0.01;              % Time step

% Define control gains
Kp_x = 0.2;              % Proportional gain for cart position
Kp_alpha = 12;          % Proportional gain for pendulum angle
Kd_alpha = 3;           % Derivative gain for pendulum angular velocity

% Parameters for simulation
N = 800;                % Number of time steps to simulate
u_t = zeros(N,1);       % Array to record inputs
x_t = zeros(N,1);       % Array to record position of cart
alpha_t = zeros(N,1);   % Array to record angle of the pendulum

for k = 1:N
    % Error calculations for position (Proportional term)
    x_error = x-x_ref;

    % Control law for the pendulum using feedback linearization
    v_alpha = -Kp_alpha * alpha - Kd_alpha * alpha_d;

    % Calculate the overall control input u
    u = -(Mp + Mc) * g * tan(alpha) + Mp * lp * sin(alpha) * alpha_d^2 + ...
        (1 / (Mp * lp * cos(alpha)) * (Mp + Mc) * (Jp + Mp * lp^2) - Mp * lp * cos(alpha)) * (v_alpha)+ ...
        Kp_x*(pi-abs(alpha))/pi*x_error;
    % Dynamics update for cart
    x_dd_new = 1 / (Mc + Mp) * (u + Mp * lp * alpha_dd * cos(alpha) - Mp * lp * alpha_d^2 * sin(alpha));
    x_d = x_d + dt * x_dd - dt * Beq * x_d; % including friction (Beq) between cart and rail
    x = x + dt * x_d;

    % Dynamics update for pendulum
    alpha_dd_new = 1 / (Jp + Mp * lp^2) * (Mp * lp * cos(alpha) * x_dd_new + Mp * lp * g * sin(alpha));
    alpha_d = alpha_d + dt * alpha_dd;
    alpha = alpha + dt * alpha_d;

    % Update acceleration with newly computed values
    x_dd = x_dd_new;
    alpha_dd = alpha_dd_new;

    % Store data for plotting
    x_t(k) = x;
    alpha_t(k) = alpha;
    % convert from force to voltage
    u = 1/eta_m*((-eta_g*Kg*Kt)/(Rm*r_mp*u)*(Kg*Km*x_d)-r_mp);
    u_t(k) = u;  % Storing control input

    % Drawing the simulation (Assuming drawpend_FIG_fl is defined)
    if mod(k, 5) == 0
        drawpend_FIG_fl([x, alpha], 1, k * dt);
        pause(0.05);
    end
end

%% Plot the cart position, pendulum angle and input over the N time-steps
figure('Name','Simulation Results')
timeline = linspace(0,N*dt,N);
subplot(2,2,1)
plot(timeline,x_t)
title('Cart Position')
ylabel('Position (m)')
xlabel('Time (s)')
subplot(2,2,2)
plot(timeline,alpha_t)
title('Pole Angle')
xlabel('Time (s)')
ylabel('Angle (rad)')
subplot(2,2,3)
plot(timeline,u_t)
title('Control input')
xlabel('Time (s)')
ylabel('Voltage [V]')