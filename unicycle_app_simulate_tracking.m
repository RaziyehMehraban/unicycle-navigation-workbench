function tracking = unicycle_app_simulate_tracking(traj,p,env)
%UNICYCLE_APP_SIMULATE_TRACKING Simulate two-layer differential-drive control.
% State: [x;y;theta;v;omega]. Fixed-step RK4 integration.
% The model includes an outer trajectory controller, inner proportional
% velocity control, torque mixing, and first-order velocity dynamics.

    required={'t','x','y','theta','v','omega'};
    for k=1:numel(required)
        if ~isfield(traj,required{k})
            error('Reference trajectory is missing field "%s".',required{k});
        end
    end
    for k=1:numel(required)
        value=traj.(required{k});
        traj.(required{k})=double(value(:));
    end
    nRef=numel(traj.t);
    if nRef<3 || any(~isfinite(traj.t)) || any(diff(traj.t)<=0)
        error('Reference time vector must be strictly increasing and contain at least 3 samples.');
    end
    for k=2:numel(required)
        if numel(traj.(required{k}))~=nRef || any(~isfinite(traj.(required{k})))
            error('Reference field %s has invalid length or values.',required{k});
        end
    end

    Ts=p.sampleTime;
    settle=p.settleTime;
    t0=traj.t(1);
    tEnd=traj.t(end)+settle;
    t=(t0:Ts:tEnd).';
    if t(end)<tEnd-1e-10, t(end+1,1)=tEnd; else, t(end)=tEnd; end
    N=numel(t);

    z=zeros(N,5);
    r0=referenceAt(t(1),traj);
    z(1,:)=[r0.x r0.y r0.theta 0 0];

    % Nominal torque-mixing and plant coefficients.
    mixLinear=4.0;
    mixAngular=2/25;
    accelLinear=1/8;
    accelAngular=25/4;

    for i=1:N-1
        dt=t(i+1)-t(i);
        zi=z(i,:).'; ti=t(i);
        k1=rhs(ti,zi,traj,p,mixLinear,mixAngular,accelLinear,accelAngular);
        k2=rhs(ti+dt/2,zi+dt*k1/2,traj,p,mixLinear,mixAngular,accelLinear,accelAngular);
        k3=rhs(ti+dt/2,zi+dt*k2/2,traj,p,mixLinear,mixAngular,accelLinear,accelAngular);
        k4=rhs(ti+dt,zi+dt*k3,traj,p,mixLinear,mixAngular,accelLinear,accelAngular);
        zn=zi+dt*(k1+2*k2+2*k3+k4)/6;
        if any(~isfinite(zn)), error('Numerical instability at t=%.4f s.',ti); end
        z(i+1,:)=zn.';
    end

    x=z(:,1); y=z(:,2); theta=z(:,3); v=z(:,4); omega=z(:,5);
    xRef=zeros(N,1); yRef=xRef; thetaRef=xRef; vRef=xRef; omegaRef=xRef;
    vDes=xRef; omegaDes=xRef; eX=xRef; eY=xRef; eTheta=xRef;
    eV=xRef; eOmega=xRef; uV=xRef; uOmega=xRef; tau1=xRef; tau2=xRef;
    vDot=xRef; omegaDot=xRef; saturation=false(N,1);

    for i=1:N
        ref=referenceAt(t(i),traj);
        sig=signals(z(i,:).',ref,p,mixLinear,mixAngular,accelLinear,accelAngular);
        xRef(i)=ref.x; yRef(i)=ref.y; thetaRef(i)=ref.theta;
        vRef(i)=ref.v; omegaRef(i)=ref.omega;
        vDes(i)=sig.vDesired; omegaDes(i)=sig.omegaDesired;
        eX(i)=sig.eX; eY(i)=sig.eY; eTheta(i)=sig.eTheta;
        eV(i)=sig.eV; eOmega(i)=sig.eOmega;
        uV(i)=sig.uV; uOmega(i)=sig.uOmega;
        tau1(i)=sig.tau1; tau2(i)=sig.tau2;
        vDot(i)=sig.vDot; omegaDot(i)=sig.omegaDot;
        saturation(i)=sig.commandSaturated;
    end

    ePos=hypot(xRef-x,yRef-y);
    eHeading=atan2(sin(thetaRef-theta),cos(thetaRef-theta));
    lateral=abs(v.*omega);
    clearancePerObstacle=inf(size(env.obstacles,1),1);
    for j=1:size(env.obstacles,1)
        d=hypot(x-env.obstacles(j,1),y-env.obstacles(j,2));
        clearancePerObstacle(j)=min(d-env.obstacles(j,3)-env.robotRadius-env.safetyMargin);
    end
    if isempty(clearancePerObstacle)
        minClearance=inf; closestObs=0;
    else
        [minClearance,closestObs]=min(clearancePerObstacle);
    end

    tracking=struct();
    tracking.t=t; tracking.x=x; tracking.y=y; tracking.theta=theta;
    tracking.v=v; tracking.omega=omega;
    tracking.reference=struct('x',xRef,'y',yRef,'theta',thetaRef,'v',vRef,'omega',omegaRef);
    tracking.outerCommand=struct('v',vDes,'omega',omegaDes);
    tracking.outerError=struct('x',eX,'y',eY,'theta',eTheta);
    tracking.innerError=struct('v',eV,'omega',eOmega);
    tracking.innerControl=struct('uV',uV,'uOmega',uOmega);
    tracking.torque=struct('tau1',tau1,'tau2',tau2);
    tracking.acceleration=struct('vDot',vDot,'omegaDot',omegaDot,'lateral',lateral);
    tracking.error=struct('position',ePos,'heading',eHeading,'x',xRef-x,'y',yRef-y);
    tracking.obstacles=env.obstacles;
    tracking.parameters=p;
    tracking.metrics=struct( ...
        'rmseX',sqrt(mean((xRef-x).^2)), ...
        'rmseY',sqrt(mean((yRef-y).^2)), ...
        'positionRMSE',sqrt(mean(ePos.^2)), ...
        'headingRMSE',sqrt(mean(eHeading.^2)), ...
        'maximumPositionError',max(ePos), ...
        'finalPositionError',ePos(end), ...
        'finalHeadingError',abs(eHeading(end)), ...
        'maxAbsLinearSpeed',max(abs(v)), ...
        'maxAbsAngularSpeed',max(abs(omega)), ...
        'maxAbsLinearAcceleration',max(abs(vDot)), ...
        'maxAbsAngularAcceleration',max(abs(omegaDot)), ...
        'maxAbsLateralAcceleration',max(lateral), ...
        'maximumTau1',max(abs(tau1)), ...
        'maximumTau2',max(abs(tau2)), ...
        'commandSaturationFraction',mean(saturation), ...
        'clearancePerObstacle',clearancePerObstacle, ...
        'minimumClearance',minClearance, ...
        'closestObstacle',closestObs, ...
        'collisionDetected',minClearance<=0);
end

function dz=rhs(t,z,traj,p,mixLinear,mixAngular,accelLinear,accelAngular)
    ref=referenceAt(t,traj);
    sig=signals(z,ref,p,mixLinear,mixAngular,accelLinear,accelAngular);
    dz=[z(4)*cos(z(3)); z(4)*sin(z(3)); z(5); sig.vDot; sig.omegaDot];
end

function sig=signals(z,ref,p,mixLinear,mixAngular,accelLinear,accelAngular)
    x=z(1); y=z(2); theta=z(3); v=z(4); omega=z(5);
    dx=ref.x-x; dy=ref.y-y;
    eX=cos(theta)*dx+sin(theta)*dy;
    eY=-sin(theta)*dx+cos(theta)*dy;
    eTheta=atan2(sin(ref.theta-theta),cos(ref.theta-theta));

    vRaw=ref.v*cos(eTheta)+p.kx*eX;
    omegaRaw=ref.omega+p.ky*ref.v*eY+p.kTheta*sin(eTheta);
    vDes=min(max(vRaw,-p.vMax),p.vMax);
    omegaDes=min(max(omegaRaw,-p.omegaMax),p.omegaMax);

    eV=vDes-v; eOmega=omegaDes-omega;
    uV=p.KpV*eV; uOmega=p.KpOmega*eOmega;
    tau1=mixLinear*uV+mixAngular*uOmega;
    tau2=mixLinear*uV-mixAngular*uOmega;
    vDot=accelLinear*(tau1+tau2);
    omegaDot=accelAngular*(tau1-tau2);

    sig=struct('eX',eX,'eY',eY,'eTheta',eTheta, ...
        'vDesired',vDes,'omegaDesired',omegaDes, ...
        'eV',eV,'eOmega',eOmega,'uV',uV,'uOmega',uOmega, ...
        'tau1',tau1,'tau2',tau2,'vDot',vDot,'omegaDot',omegaDot, ...
        'commandSaturated',abs(vRaw-vDes)>1e-10 || abs(omegaRaw-omegaDes)>1e-10);
end

function ref=referenceAt(t,traj)
    tt=traj.t(:); tq=min(max(t,tt(1)),tt(end));
    ref.x=interp1(tt,traj.x(:),tq,'linear');
    ref.y=interp1(tt,traj.y(:),tq,'linear');
    ref.theta=interp1(tt,traj.theta(:),tq,'linear');
    ref.v=interp1(tt,traj.v(:),tq,'linear');
    ref.omega=interp1(tt,traj.omega(:),tq,'linear');
    if t>tt(end), ref.v=0; ref.omega=0; end
end
