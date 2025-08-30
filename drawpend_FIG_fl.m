% Script for the project Task 1 of the Nonlinear Systems and Control
% Lecture at ETH Zürich. @authors Niklas Schmid, Ariel Bergmann

function drawpend_FIG_fl(state,alpha,t)
    x = state(1);
    th = state(2);
    
    % dimensions
    Lp = 0.3365; % pendulum length
    W = 0.1; % cart width
    H = 0.05; % cart height
    wr = 0.02; % wheel radius
    mr = 0.02; % mass radius
    
    % positions
    y = wr/2+H/2;
    w1x = x-0.9*W/2;
    w1y = 0;
    w2x = x+0.9*W/2-wr;
    w2y = 0;
    
    px = x - Lp*sin(th);
    py = y + Lp*cos(th);
    
    plot([-20+x 20+x],[0 0],'k','LineWidth',2) % track
    hold on
    rectangle('Position',[x-W/2,y-H/2,W,H],'Curvature',.1,'EdgeColor', [0 0 0 alpha], 'FaceColor',[0.122 0.235 0.455 alpha],'LineWidth',1.5) % cart
    rectangle('Position',[w1x,w1y,wr,wr],'Curvature',1,'EdgeColor', [0 0 0 alpha], 'FaceColor',[0 0 0 alpha],'LineWidth',1.5) % wheel
    rectangle('Position',[w2x,w2y,wr,wr],'Curvature',1,'EdgeColor', [0 0 0 alpha], 'FaceColor',[0 0 0 alpha],'LineWidth',1.5) % wheel
    
    plot([x px],[y py],'k','LineWidth',2, 'Color', [0 0 0 alpha]) % pendulum
    
    rectangle('Position',[px-mr/2,py-mr/2,mr,mr],'Curvature',1,'EdgeColor', [0 0 0 1], 'FaceColor',[0.122 0.235 0.455 1],'LineWidth',1.5) % mass at tip

    text(x,0.45,['t=',num2str(t),' s'])
    
    xlim([-1+x 1+x]);
    ylim([-0.5 0.5]);
    ax = gca;
    ax.XTick = unique(round(ax.XTick));
    
    axis equal
    set(gcf,'Position',[100 100 1000 400])
    drawnow
    hold off
    