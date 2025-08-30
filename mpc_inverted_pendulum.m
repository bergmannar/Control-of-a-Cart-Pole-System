% (c) Yajur Kumar, 2023. All rights reserved.
% Program to simulate control of inverted pendulum using Model Predictive
% Control

clear; close all; clc;
%% Inverted Pendulum Model Parameters
M = 5.0; % Mass of the cart [kg]
m = 2.0; % Mass of the pendulum [kg]
b = 0.1; % Coefficient of friction for cart [N/m/s]
lp = 0.5; % Length to pendulum center of mass [m]
g = 9.81; % Gravity [m/s^2]


%% Discretize the system
Ts = 0.1; % Sampling time [s]
sys = ss(A, B, C, D);
sys_d = c2d(sys, Ts, 'zoh'); % Discretized system
Ad = sys_d.a;
Bd = sys_d.b;
Cd = sys_d.c;


% Plot the results
t = (0:Nsim-1) * Ts;
figure(1);
subplot(3,1,1);
plot(t, y(1,:), 'LineWidth', 2);
ylabel('Cart Position (m)');
title('Inverted Pendulum MPC Control');
grid on;

subplot(3,1,2);
plot(t, y(2,:), 'LineWidth', 2);
ylabel('Pendulum Angle (rad)');
grid on;

subplot(3,1,3);
plot(t, u(:,1:Nsim), 'LineWidth', 2); % Corrected dimensions of u
xlabel('Time (s)');
ylabel('Force (N)');
grid on;

%% Animate Pendulum
figure(2);
xlim([-1, 1]);
ylim([-1, 1]);
hold on;

% Define cart and pendulum parameters
cart_width = 0.2;
cart_height = 0.1;

for k = 1:Nsim
    cla; % Clear current axes
    cart_x = y(1,k) - cart_width / 2;
    cart_y = -cart_height / 2;
    
    pendulum_x = [y(1,k), y(1,k) + l * sin(y(2,k))];
    pendulum_y = [0, -l * cos(y(2,k))];
    
    % Draw cart
    rectangle('Position', [cart_x, cart_y, cart_width, cart_height], 'FaceColor', 'b');
    
    % Draw pendulum
    plot(pendulum_x, -pendulum_y, 'r', 'LineWidth', 2);
    plot(pendulum_x(2), -pendulum_y(2), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
    
    % Draw rail
    line([-1, 1], [-cart_height/2, -cart_height/2], 'Color', 'k', 'LineWidth', 1);
    
    % Set axis limits and labels
    xlim([-1, 1]);
    ylim([-1, 1]);
    xlabel('Position (m)');
    ylabel('Height (m)');
    title('Inverted Pendulum Animation');
    
    drawnow;
    pause(0.05);
end
