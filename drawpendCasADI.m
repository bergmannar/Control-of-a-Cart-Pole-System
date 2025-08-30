function drawpendCasADI(state)

import casadi.*
x = state(1);
alpha = state(2);

% dimensions
Lp = 0.3365; % pendulum length
W = 0.1;  % cart width
H = 0.05; % cart height
wr = 0.02;  % wheel radius
mr = 0.02;  % mass radius

% positions
y = wr/2+H/2; % cart vertical position
pendx = x - Lp*sin(alpha); % pendulum tip position x
pendy = y + Lp*cos(alpha); % pendulum tip position y

plot([-10 10],[0 0],'k','LineWidth',2), hold on
RECTANGLE([x-W/2,y-H/2,W,H]); % cart
rectangle('Position',[x-0.9*W/2,0,wr,wr],'Curvature',1,'FaceColor',[0 0 0],'LineWidth',1.5); % wheel
rectangle('Position',[x+0.9*W/2-wr,0,wr,wr],'Curvature',1,'FaceColor',[0 0 0],'LineWidth',1.5); % wheel
plot([x pendx],[y pendy],'k','LineWidth',2); % pendulum
rectangle('Position',[pendx-mr/2,pendy-mr/2,mr,mr],'Curvature',1,'FaceColor',[0.122 0.235 0.455],'LineWidth',1.5); % weight at tip

axis([-1 1 -0.5 0.5]); axis equal
set(gcf,'Position',[100 100 1000 400])
drawnow, hold off