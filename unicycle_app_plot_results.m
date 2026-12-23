function fig=unicycle_app_plot_results(tr,env,p)
%UNICYCLE_APP_PLOT_RESULTS Display comprehensive two-layer tracking results.
    screen=get(groot,'ScreenSize');
    figW=min(1400,screen(3)-80);
    figH=min(820,screen(4)-120);
    figX=screen(1)+(screen(3)-figW)/2;
    figY=screen(2)+(screen(4)-figH)/2;
    fig=figure('Name','Unicycle navigation - tracking results', ...
        'Color','w','Units','pixels','Position',[figX figY figW figH]);
    t=tr.t(:);
    tEnd=t(end);
    subplot(3,3,1);
    plot(tr.reference.x,tr.reference.y,'k--','LineWidth',1.3); hold on; grid on; axis equal;
    plot(tr.x,tr.y,'b-','LineWidth',1.25);
    plot(tr.x(1),tr.y(1),'go','MarkerFaceColor','g');
    plot(tr.x(end),tr.y(end),'rs','MarkerFaceColor','r');
    a=linspace(0,2*pi,160);
    for j=1:size(env.obstacles,1)
        rr=env.obstacles(j,3)+env.robotRadius+env.safetyMargin;
        plot(env.obstacles(j,1)+rr*cos(a),env.obstacles(j,2)+rr*sin(a),'r:');
        plot(env.obstacles(j,1)+env.obstacles(j,3)*cos(a), ...
            env.obstacles(j,2)+env.obstacles(j,3)*sin(a),'r-','LineWidth',0.8);
    end
    xlabel('$x$ (m)','Interpreter','latex'); ylabel('$y$ (m)','Interpreter','latex');
    title('Reference and actual path','Interpreter','latex');
    legend('Reference','Actual','Start','Final','Inflated obstacle','Obstacle', ...
        'Location','best','Interpreter','latex');

    ax2=subplot(3,3,2);
    plot(t,tr.error.position,'LineWidth',1.1); grid on;
    xlabel('Time (s)','Interpreter','latex'); ylabel('Position error (m)','Interpreter','latex');
    title(sprintf('Position RMSE = %.4f m',tr.metrics.positionRMSE),'Interpreter','latex');

    ax3=subplot(3,3,3);
    plot(t,rad2deg(tr.error.heading),'LineWidth',1.1); grid on;
    xlabel('Time (s)','Interpreter','latex'); ylabel('Heading error (deg)','Interpreter','latex');
    title(sprintf('Heading RMSE = %.3f deg',rad2deg(tr.metrics.headingRMSE)),'Interpreter','latex');

    ax4=subplot(3,3,4);
    plot(t,tr.reference.v,'k--',t,tr.v,'b-',t,tr.outerCommand.v,'r:','LineWidth',1.0); grid on;
    xlabel('Time (s)','Interpreter','latex'); ylabel('$v$ (m/s)','Interpreter','latex');
    title('Linear velocity','Interpreter','latex');
    legend('Reference','Actual','Command','Interpreter','latex');

    ax5=subplot(3,3,5);
    plot(t,tr.reference.omega,'k--',t,tr.omega,'b-',t,tr.outerCommand.omega,'r:','LineWidth',1.0); grid on;
    xlabel('Time (s)','Interpreter','latex'); ylabel('$\omega$ (rad/s)','Interpreter','latex');
    title('Angular velocity','Interpreter','latex');
    legend('Reference','Actual','Command','Interpreter','latex');

    ax6=subplot(3,3,6);
    plot(t,tr.torque.tau1,'b-',t,tr.torque.tau2,'m-','LineWidth',1.0); grid on;
    xlabel('Time (s)','Interpreter','latex'); ylabel('Torque signal','Interpreter','latex');
    title('Wheel torque commands','Interpreter','latex');
    legend('$\tau_1$','$\tau_2$','Interpreter','latex');

    ax7=subplot(3,3,7);
    plot(t,tr.acceleration.vDot,'b-',t,tr.acceleration.omegaDot,'m-','LineWidth',1.0); grid on;
    xlabel('Time (s)','Interpreter','latex'); ylabel('Acceleration','Interpreter','latex');
    title('Plant accelerations','Interpreter','latex');
    legend('$\dot{v}$','$\dot{\omega}$','Interpreter','latex');

    ax8=subplot(3,3,8);
    plot(t,tr.reference.theta,'k--',t,tr.theta,'b-','LineWidth',1.0); grid on;
    xlabel('Time (s)','Interpreter','latex'); ylabel('$\theta$ (rad)','Interpreter','latex');
    title('Heading','Interpreter','latex');
    legend('Reference','Actual','Interpreter','latex');

    ax9=subplot(3,3,9);
    plot(t,tr.innerError.v,'b-',t,tr.innerError.omega,'m-','LineWidth',1.0); grid on;
    xlabel('Time (s)','Interpreter','latex'); ylabel('Inner-loop error','Interpreter','latex');
    title('Velocity-controller errors','Interpreter','latex');
    legend('$e_v$','$e_{\omega}$','Interpreter','latex');

    sgtitle(sprintf('Two-layer tracking: position RMSE = %.4f m, minimum clearance = %.3f m', ...
        tr.metrics.positionRMSE,tr.metrics.minimumClearance),'Interpreter','latex');

    % Keep all time histories on the exact simulation interval.
    timeAxes=[ax2 ax3 ax4 ax5 ax6 ax7 ax8 ax9];
    tickEnd=5*floor(tEnd/5);
    timeTicks=0:5:tickEnd;
    if isempty(timeTicks), timeTicks=0; end
    for k=1:numel(timeAxes)
        set(timeAxes(k),'XLim',[0 tEnd],'XTick',timeTicks);
    end

    % Apply LaTeX tick-label rendering after all subplot axes exist.
    set(findall(fig,'Type','axes'),'TickLabelInterpreter','latex');
end
