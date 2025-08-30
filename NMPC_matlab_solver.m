%% Non-linear MPC Matlab solver

% Create Nonlinear MPC Controller
nx = 4;
ny = 2;
nu = 1;
nlobj = nlmpc(nx,ny,nu);
Ts = 0.1;
nlobj.Ts = Ts;

nlobj.PredictionHorizon = 15;
nlobj.ControlHorizon = 15;

% Specify Nonlinear Plant Model
nlobj.Model.StateFcn = 'integrate_pendcart';
nlobj.Model.IsContinuousTime = false;
nlobj.Model.NumberOfParameters = 1;
nlobj.Model.OutputFcn = 'output_pendcart';
nlobj.Jacobian.OutputFcn = @(x,mv,Ts) [1 0 0 0; 0 1 0 0];

% Cost and constraints
nlobj.Weights.OutputVariables = [30 50];
nlobj.Weights.ManipulatedVariablesRate = 0.02;

nlobj.OV(1).Min = 0;
OutputVariables(1).MinECR = 1; % 0 - hard / 1 - soft
nlobj.OV(1).Max = 0.6;
OutputVariables(1).MinECR = 1; % 0 - hard / 1 - soft

nlobj.MV.Min = -10; % hard by default
nlobj.MV.Max = 10; % hard by default

% constraints on rate of change of control input
%nlobj.MV(1).RateMin = -3; % hard by default
%nlobj.MV(1).RateMax = 3; % hard by default

% Terminal equality constraint
nmpcObj.Optimization.CustomEqConFcn = @myEqConFunction;

% Validate
x0 = [0.1;-pi/2;0.1;0.3];
u0 = 2;
validateFcns(nlobj,x0,u0,[],{Ts});

% State estimation
P0 = diag([0.01, 0.01, 0.01, 0.01]);  % Example initial covariance
processNoise = diag([0.01, 0.01, 0.01, 0.01]);  % Process noise covariance
measurementNoise = diag([0.05, 0.05]);  % Measurement noise covariance
EKF = extendedKalmanFilter(@(x, mv) x + pendcart(x, mv) * Ts, ...
    @(x) [x(1); x(2)], [0;-pi;0;0], 'ProcessNoise', processNoise, 'MeasurementNoise', measurementNoise);

x = [0;-pi;0;0];
mv = 0;   
EKF.State = x;
y = [x(1);x(2)];
yref1 = [0 0];
yref2 = [0 0];

nloptions = nlmpcmoveopt;
nloptions.Parameters = {Ts};

hbar = waitbar(0,'Simulation Progress');
xHistory = x;
Nsim = 30;

control_input = zeros(Nsim);

for ct = 1:Nsim
     % Set references
     if ct<Nsim/2
        yref = yref1;
     else
        yref = yref2;
     end
    % Correct previous prediction using current measurement.
    xk = correct(EKF, y);

    % Compute optimal control moves.
    [mv,nloptions,info] = nlmpcmove(nlobj,xk,mv,yref,[],nloptions);

    disp(info.ExitFlag)
    control_input(ct) = mv;

    % Predict prediction model states for the next iteration.
    predict(EKF, mv);

    % Implement first optimal control move and update plant states.
    x = integrate_pendcart(x,mv,Ts);

    % Generate sensor data with some white noise.
    y = x([1 2]) + randn(2,1)*0.01;
    
    % Save plant states for display.
    xHistory = [xHistory x]; %#ok<*AGROW>
    waitbar(ct/Nsim,hbar);
 end
 close(hbar)

% Plot pendulum

figure;
for i = 1:Nsim
drawpend(xHistory(:,i));
end

figure;

subplot(2,2,1)
plot(0:Nsim,xHistory(1,:))
xlabel('time')
ylabel('x')
title('cart position')

subplot(2,2,2)
plot(0:Nsim,xHistory(3,:))
xlabel('time')
ylabel('xdot')
title('cart velocity')

subplot(2,2,3)
plot(0:Nsim,xHistory(2,:))
xlabel('time')
ylabel('alpha')
title('pendulum angle')

subplot(2,2,4)
plot(0:Nsim-1,control_input(:,1))
xlabel('time')
ylabel('voltage [V]')
title('control input')

figure;
% Loop through each dt-second interval
for t = 1:2:Nsim
        
    % Calculate transparency level
    alpha = 0.1; % Linearly increasing transparency
    
    % Draw figure with increasing transparency
    drawpend_FIG(xHistory(:, t), alpha);
    hold on;

    if xHistory(2,t) == 0
    drawpend_FIG(xHistory(:,t),alpha)
        break
    end
  
end

hold off;