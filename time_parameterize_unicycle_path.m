function traj = time_parameterize_unicycle_path(selectedPrimitives, pathStates, opts)
%TIME_PARAMETERIZE_UNICYCLE_PATH Time-parameterize a mixed unicycle path.
%
% Supports:
%   * Forward translation primitives
%   * Reverse translation primitives
%   * Curved forward/reverse primitives
%   * In-place rotation primitives
%
% Translation primitives of the same travel direction are grouped into a
% continuous arc-length phase. In-place rotations and direction changes
% split phases. Each phase starts and ends at zero translational speed or
% zero angular speed, respectively. This is conservative but physically
% consistent for a library containing separate translation/rotation moves.
%
% For translation phases, a forward/backward pass enforces linear-speed,
% angular-speed, lateral-acceleration and tangential-acceleration limits.
% Angular acceleration is checked using
%   alpha = a_t*kappa + v_path^2*d(kappa)/ds
% and, when needed, the phase is uniformly slowed.
%
% For in-place rotation phases, angular distance is time-parameterized with
% forward/backward angular-acceleration passes. Translation speed is zero.
%
% The output is sampled uniformly at opts.sampleTime (with a final endpoint
% sample appended when total time is not an integer multiple of sampleTime).
%
% Acceleration limits are configurable design constraints and should be
% validated against the dynamics of the target robot.

    if nargin < 3 || isempty(opts), opts = struct(); end
    opts = mergeOptions(defaultOptions(), opts);
    validateInputs(selectedPrimitives, pathStates, opts);

    nPrim = numel(selectedPrimitives);
    primitiveInfo = repmat(struct('type','','direction',0),nPrim,1);
    for k = 1:nPrim
        primitiveInfo(k) = classifyPrimitive(selectedPrimitives(k), opts);
    end

    % Split the selected primitive sequence into translational phases and
    % individual in-place rotations. Adjacent forward primitives are grouped;
    % adjacent reverse primitives are grouped. A direction change is a stop.
    phases = struct('type',{},'indices',{},'direction',{});
    k = 1;
    while k <= nPrim
        if strcmp(primitiveInfo(k).type,'rotation')
            phases(end+1) = struct('type','rotation','indices',k,'direction',0); %#ok<AGROW>
            k = k + 1;
        else
            dir = primitiveInfo(k).direction;
            last = k;
            while last < nPrim && strcmp(primitiveInfo(last+1).type,'translation') && ...
                    primitiveInfo(last+1).direction == dir
                last = last + 1;
            end
            phases(end+1) = struct('type','translation', ...
                'indices',k:last,'direction',dir); %#ok<AGROW>
            k = last + 1;
        end
    end

    % Assemble phase-wise time samples. The next phase's first sample is
    % omitted because it duplicates the preceding phase's endpoint.
    raw = emptyRawTrajectory();
    timeOffset = 0;
    pathOffset = 0;
    totalRotationAngle = 0;
    translationTime = 0;
    rotationTime = 0;
    maxJoinPositionError = 0;
    maxJoinHeadingError = 0;

    for phaseIdx = 1:numel(phases)
        ph = phases(phaseIdx);
        if strcmp(ph.type,'translation')
            local = buildTranslationPhase(selectedPrimitives,pathStates, ...
                ph.indices,ph.direction,opts);
            local.s = local.s + pathOffset;
            pathOffset = pathOffset + local.pathLength;
            translationTime = translationTime + local.t(end);
            maxJoinPositionError = max(maxJoinPositionError,local.joinPositionError);
            maxJoinHeadingError = max(maxJoinHeadingError,local.joinHeadingError);
        else
            local = buildRotationPhase(selectedPrimitives(ph.indices), ...
                pathStates(ph.indices,:),ph.indices,opts);
            local.s = local.s + pathOffset;
            totalRotationAngle = totalRotationAngle + local.rotationAngle;
            rotationTime = rotationTime + local.t(end);
        end

        if isempty(raw.t)
            raw = local;
        else
            % Validate joins between translation and rotation phases as well
            % as joins internal to grouped translation phases.
            phasePosError = hypot(local.x(1)-raw.x(end),local.y(1)-raw.y(end));
            phaseHeadingError = abs(atan2(sin(local.theta(1)-raw.theta(end)), ...
                cos(local.theta(1)-raw.theta(end))));
            maxJoinPositionError = max(maxJoinPositionError,phasePosError);
            maxJoinHeadingError = max(maxJoinHeadingError,phaseHeadingError);
            if phasePosError > opts.joinPositionTolerance
                error('Path phase join %d has position mismatch %.3g m.',phaseIdx-1,phasePosError);
            end
            if phaseHeadingError > opts.joinHeadingTolerance
                error('Path phase join %d has heading mismatch %.3g rad.',phaseIdx-1,phaseHeadingError);
            end
            keep = 2:numel(local.t);
            if isempty(keep)
                error('A generated phase contains fewer than two time samples.');
            end
            raw.t = [raw.t; timeOffset + local.t(keep)]; %#ok<AGROW>
            fields = {'x','y','theta','v','omega','curvature', ...
                'curvatureSlope','aTangential','aLateral','alpha','s', ...
                'primitiveAtSample','phaseTypeAtSample'};
            for f = 1:numel(fields)
                name = fields{f};
                localValues = local.(name);
                raw.(name) = [raw.(name); localValues(keep)]; %#ok<AGROW>
            end
        end
        timeOffset = timeOffset + local.t(end);
    end

    if numel(raw.t) < 3 || any(diff(raw.t) <= 0)
        error('The assembled trajectory has an invalid time vector.');
    end

    % Unwrap heading across phase boundaries (important for rotations that
    % cross 0/2*pi, e.g. 315 deg -> 0 deg).
    raw.theta = unwrap(raw.theta(:));

    % Re-sample all phases on one global, uniform sample grid.
    t = (0:opts.sampleTime:timeOffset).';
    if isempty(t) || timeOffset-t(end) > 1e-10
        t = [t; timeOffset];
    else
        t(end) = timeOffset;
    end
    if numel(t) < 3
        error('The generated trajectory is too short to sample.');
    end

    traj = struct();
    traj.t = t;
    fields = {'x','y','theta','v','omega','curvature','curvatureSlope', ...
        'aTangential','aLateral','alpha','s','primitiveAtSample'};
    for f = 1:numel(fields)
        name = fields{f};
        traj.(name) = interp1(raw.t,raw.(name),t,'linear');
    end
    % Phase labels are categorical; use the nearest raw sample.
    phaseIndex = interp1(raw.t,double(raw.phaseTypeAtSample),t,'nearest','extrap');
    traj.phaseTypeAtSample = phaseIndex;

    traj.pathLength = pathOffset;                 % translation distance only
    traj.totalTime = timeOffset;
    traj.translationTime = translationTime;
    traj.rotationTime = rotationTime;
    traj.totalRotationAngle = totalRotationAngle;
    traj.globalTimeScale = 1.0;
    traj.limits = opts;
    traj.diagnostics = struct();
    traj.diagnostics.maxLinearSpeed = max(abs(traj.v));
    traj.diagnostics.maxAngularSpeed = max(abs(traj.omega));
    traj.diagnostics.maxTangentialAcceleration = max(abs(traj.aTangential));
    traj.diagnostics.maxAngularAcceleration = max(abs(traj.alpha));
    traj.diagnostics.maxLateralAcceleration = max(abs(traj.aLateral));
    traj.diagnostics.maxEndpointJoinPositionError = maxJoinPositionError;
    traj.diagnostics.maxEndpointJoinHeadingError = maxJoinHeadingError;
    endpointCurvatures = zeros(2*nPrim,1);
    for k = 1:nPrim
        endpointCurvatures(2*k-1) = double(selectedPrimitives(k).curvature(1));
        endpointCurvatures(2*k) = double(selectedPrimitives(k).curvature(end));
    end
    traj.diagnostics.maxPrimitiveEndpointCurvature = max(abs(endpointCurvatures));
    traj.diagnostics.rotationPrimitiveCount = sum(strcmp({primitiveInfo.type},'rotation'));
    traj.diagnostics.translationPhaseCount = sum(strcmp({phases.type},'translation'));
    traj.diagnostics.rotationPhaseCount = sum(strcmp({phases.type},'rotation'));
    traj.diagnostics.supportsReverse = any([primitiveInfo.direction] < 0);
    traj.diagnostics.maxSampleInterval = max(diff(traj.t));
    traj.diagnostics.minSampleInterval = min(diff(traj.t));

    validateTrajectory(traj,opts);
end

function info = classifyPrimitive(p,opts)
    x = double(p.x(:));
    y = double(p.y(:));
    theta = unwrap(double(p.theta(:)));
    translationLength = sum(hypot(diff(x),diff(y)));
    angleChange = theta(end)-theta(1);
    action = lower(char(p.action));

    isRotation = contains(action,'rotate') || ...
        (translationLength <= opts.rotationPositionTolerance && ...
         abs(angleChange) > opts.rotationAngleTolerance);

    if isRotation
        if abs(angleChange) <= opts.rotationAngleTolerance
            error('Primitive %s is classified as a rotation but has negligible angle change.',p.action);
        end
        if max(hypot(x-x(1),y-y(1))) > opts.rotationPositionTolerance
            error('Rotation primitive %s has nonzero translational displacement.',p.action);
        end
        info = struct('type','rotation','direction',0);
        return;
    end

    if translationLength <= opts.minimumSegmentLength
        error(['Primitive %s has neither meaningful translation nor rotation. ' ...
            'It cannot be time-parameterized.'],p.action);
    end

    direction = 0;
    if isfield(p,'vProfile') && ~isempty(p.vProfile)
        vp = double(p.vProfile(:));
        nz = vp(abs(vp) > 1e-8);
        if ~isempty(nz), direction = sign(median(nz)); end
    elseif isfield(p,'vCommand')
        direction = sign(double(p.vCommand));
    end
    if direction == 0
        if contains(action,'reverse')
            direction = -1;
        else
            direction = 1;
        end
    end
    info = struct('type','translation','direction',direction);
end

function local = buildTranslationPhase(primitives,pathStates,indices,direction,opts)
    X = zeros(0,1); Y = zeros(0,1); Theta = zeros(0,1);
    Kappa = zeros(0,1); speedCaps = zeros(0,1); primitiveMap = zeros(0,1);
    maxJoinPositionError = 0; maxJoinHeadingError = 0;

    for ii = 1:numel(indices)
        k = indices(ii);
        p = primitives(k);
        q0 = double(pathStates(k,:));
        xk = q0(1) + double(p.x(:));
        yk = q0(2) + double(p.y(:));
        thetaLocal = unwrap(double(p.theta(:)));
        tk = q0(3) + (thetaLocal-thetaLocal(1));
        kk = double(p.curvature(:));
        n = numel(xk);
        if numel(yk)~=n || numel(tk)~=n || numel(kk)~=n
            error('Primitive %d has inconsistent x/y/theta/curvature sample counts.',k);
        end

        if opts.respectPrimitiveSpeedCaps && isfield(p,'vProfile') && ~isempty(p.vProfile)
            vp = abs(double(p.vProfile(:)));
            if numel(vp) ~= n
                cap = max(vp);
                vp = cap*ones(n,1);
            end
        elseif opts.respectPrimitiveSpeedCaps && isfield(p,'vCommand')
            cap = abs(double(p.vCommand));
            vp = cap*ones(n,1);
        else
            vp = opts.maxLinearSpeed*ones(n,1);
        end
        if any(vp <= 0)
            nonzero = vp(vp > 1e-8);
            if isempty(nonzero)
                error('Translation primitive %s has no positive speed cap.',p.action);
            end
            vp(vp <= 0) = min(nonzero);
        end
        vp = min(vp,opts.maxLinearSpeed);

        if ii == 1
            keep = (1:n).';
        else
            posErr = hypot(xk(1)-X(end),yk(1)-Y(end));
            headErr = abs(atan2(sin(tk(1)-Theta(end)),cos(tk(1)-Theta(end))));
            maxJoinPositionError = max(maxJoinPositionError,posErr);
            maxJoinHeadingError = max(maxJoinHeadingError,headErr);
            if posErr > opts.joinPositionTolerance
                error('Translation phase join at primitive %d has position mismatch %.3g m.',k,posErr);
            end
            if headErr > opts.joinHeadingTolerance
                error('Translation phase join at primitive %d has heading mismatch %.3g rad.',k,headErr);
            end
            keep = (2:n).';
        end
        X = [X;xk(keep)]; %#ok<AGROW>
        Y = [Y;yk(keep)]; %#ok<AGROW>
        Theta = [Theta;tk(keep)]; %#ok<AGROW>
        Kappa = [Kappa;kk(keep)]; %#ok<AGROW>
        speedCaps = [speedCaps;vp(keep)]; %#ok<AGROW>
        primitiveMap = [primitiveMap;repmat(k,numel(keep),1)]; %#ok<AGROW>
    end

    Theta = unwrap(Theta);
    ds = hypot(diff(X),diff(Y));
    if any(ds <= opts.minimumSegmentLength)
        bad = find(ds <= opts.minimumSegmentLength,1,'first');
        error('Translation phase contains a zero-length sample segment at index %d.',bad);
    end
    s = [0;cumsum(ds)];
    pathLength = s(end);

    absK = abs(Kappa);
    vByOmega = inf(size(s));
    vByLateral = inf(size(s));
    curved = absK > opts.curvatureEpsilon;
    vByOmega(curved) = opts.maxAngularSpeed./absK(curved);
    vByLateral(curved) = sqrt(opts.maxLateralAcceleration./absK(curved));
    vLimit = min([opts.maxLinearSpeed*ones(size(s)),vByOmega,vByLateral,speedCaps],[],2);

    vNode = vLimit;
    vNode(1) = 0;
    vNode(end) = 0;
    for i = 2:numel(vNode)
        reachable = sqrt(max(0,vNode(i-1)^2 + 2*opts.maxTangentialAcceleration*ds(i-1)));
        vNode(i) = min(vNode(i),reachable);
    end
    for i = numel(vNode)-1:-1:1
        reachable = sqrt(max(0,vNode(i+1)^2 + 2*opts.maxTangentialAcceleration*ds(i)));
        vNode(i) = min(vNode(i),reachable);
    end

    [aSeg,alphaSeg] = translationSegmentAccelerations(vNode,s,Kappa);
    alphaMax = max([0;abs(alphaSeg)]);
    angularScale = 1.0;
    if alphaMax > opts.maxAngularAcceleration*(1+opts.accelerationTolerance)
        angularScale = min(1.0,sqrt(opts.maxAngularAcceleration/alphaMax));
        vNode = angularScale*vNode;
        [aSeg,alphaSeg] = translationSegmentAccelerations(vNode,s,Kappa);
    end

    denominator = vNode(1:end-1)+vNode(2:end);
    if any(denominator <= opts.minimumSpeedSum)
        error('Translation phase cannot be time-parameterized because a segment has zero endpoint speeds.');
    end
    dtSeg = 2*ds./denominator;
    tNode = [0;cumsum(dtSeg)];
    totalTime = tNode(end);
    tLocal = uniformTime(totalTime,opts.sampleTime);

    seg = discretize(tLocal,tNode);
    seg(isnan(seg) & abs(tLocal-totalTime)<=1e-9) = numel(dtSeg);
    if any(isnan(seg)), error('Could not map translation time samples to path segments.'); end
    seg = max(1,min(numel(dtSeg),seg));
    tau = tLocal-tNode(seg);
    sTime = s(seg)+vNode(seg).*tau+0.5*aSeg(seg).*tau.^2;
    sTime = max(0,min(pathLength,sTime));
    vMag = max(0,vNode(seg)+aSeg(seg).*tau);

    xRef = interp1(s,X,sTime,'linear');
    yRef = interp1(s,Y,sTime,'linear');
    thetaRef = interp1(s,Theta,sTime,'linear');
    kappaRef = interp1(s,Kappa,sTime,'linear');
    dkappaDs = gradient(Kappa,s);
    dkappaRef = interp1(s,dkappaDs,sTime,'linear');
    vRef = direction*vMag;
    % s increases along the stored geometric primitive. For reverse motion,
    % body speed is negative but the heading still advances with path s.
    omegaRef = vMag.*kappaRef;
    aTangential = direction*aSeg(seg);
    alphaRef = aSeg(seg).*kappaRef + vMag.^2.*dkappaRef;
    aLateral = vRef.*omegaRef;
    primitiveAt = interp1(s,primitiveMap,sTime,'nearest','extrap');

    local = struct('t',tLocal,'x',xRef(:),'y',yRef(:),'theta',thetaRef(:), ...
        'v',vRef(:),'omega',omegaRef(:),'curvature',kappaRef(:), ...
        'curvatureSlope',dkappaRef(:),'aTangential',aTangential(:), ...
        'aLateral',aLateral(:),'alpha',alphaRef(:),'s',sTime(:), ...
        'primitiveAtSample',primitiveAt(:),'phaseTypeAtSample',ones(numel(tLocal),1), ...
        'pathLength',pathLength,'rotationAngle',0, ...
        'joinPositionError',maxJoinPositionError,'joinHeadingError',maxJoinHeadingError, ...
        'angularTimeScale',angularScale);
end

function local = buildRotationPhase(p,q0,primitiveIndex,opts)
    thetaLocal = unwrap(double(p.theta(:)));
    deltaTheta = thetaLocal(end)-thetaLocal(1);
    if abs(deltaTheta) <= opts.rotationAngleTolerance
        error('Rotation primitive %s has negligible angular displacement.',p.action);
    end
    direction = sign(deltaTheta);
    phi = direction*(thetaLocal-thetaLocal(1));
    phi(1) = 0;
    dPhi = diff(phi);
    if any(dPhi <= opts.minimumAngleSegment)
        error('Rotation primitive %s has non-monotonic or zero angular samples.',p.action);
    end
    totalAngle = phi(end);

    if opts.respectPrimitiveSpeedCaps && isfield(p,'omegaProfile') && ~isempty(p.omegaProfile)
        omegaCap = max(abs(double(p.omegaProfile(:))));
    elseif opts.respectPrimitiveSpeedCaps && isfield(p,'omegaCommand')
        omegaCap = abs(double(p.omegaCommand));
    else
        omegaCap = opts.maxAngularSpeed;
    end
    omegaCap = min(opts.maxAngularSpeed,omegaCap);
    if omegaCap <= 0, error('Rotation primitive %s has zero angular-speed cap.',p.action); end

    % Angular trapezoidal/triangular speed profile: zero rate at both ends.
    wNode = omegaCap*ones(size(phi));
    wNode(1)=0; wNode(end)=0;
    for i = 2:numel(wNode)
        reachable = sqrt(max(0,wNode(i-1)^2+2*opts.maxAngularAcceleration*dPhi(i-1)));
        wNode(i)=min(wNode(i),reachable);
    end
    for i = numel(wNode)-1:-1:1
        reachable = sqrt(max(0,wNode(i+1)^2+2*opts.maxAngularAcceleration*dPhi(i)));
        wNode(i)=min(wNode(i),reachable);
    end

    alphaSeg = diff(wNode.^2)./(2*dPhi);
    denom = wNode(1:end-1)+wNode(2:end);
    if any(denom<=opts.minimumSpeedSum)
        error('Rotation primitive %s cannot be time-parameterized.',p.action);
    end
    dtSeg = 2*dPhi./denom;
    tNode = [0;cumsum(dtSeg)];
    totalTime = tNode(end);
    tLocal = uniformTime(totalTime,opts.sampleTime);

    seg = discretize(tLocal,tNode);
    seg(isnan(seg) & abs(tLocal-totalTime)<=1e-9)=numel(dtSeg);
    if any(isnan(seg)), error('Could not map rotation time samples to angular segments.'); end
    seg=max(1,min(numel(dtSeg),seg));
    tau=tLocal-tNode(seg);
    phiTime=phi(seg)+wNode(seg).*tau+0.5*alphaSeg(seg).*tau.^2;
    wMag=max(0,wNode(seg)+alphaSeg(seg).*tau);

    x0=double(q0(1))+double(p.x(1));
    y0=double(q0(2))+double(p.y(1));
    theta0=double(q0(3));
    thetaRef=theta0+direction*phiTime;
    omegaRef=direction*wMag;
    n=numel(tLocal);

    local=struct('t',tLocal,'x',x0*ones(n,1),'y',y0*ones(n,1), ...
        'theta',thetaRef(:),'v',zeros(n,1),'omega',omegaRef(:), ...
        'curvature',zeros(n,1),'curvatureSlope',zeros(n,1), ...
        'aTangential',zeros(n,1),'aLateral',zeros(n,1), ...
        'alpha',direction*alphaSeg(seg),'s',zeros(n,1), ...
        'primitiveAtSample',primitiveIndex*ones(n,1), ...
        'phaseTypeAtSample',2*ones(n,1),'pathLength',0, ...
        'rotationAngle',totalAngle,'joinPositionError',0,'joinHeadingError',0, ...
        'angularTimeScale',1.0);
end

function [aSeg,alphaSeg] = translationSegmentAccelerations(vNode,s,kappa)
    ds=diff(s);
    aSeg=diff(vNode.^2)./(2*ds);
    kMid=0.5*(kappa(1:end-1)+kappa(2:end));
    v2Mid=0.5*(vNode(1:end-1).^2+vNode(2:end).^2);
    dkds=diff(kappa)./ds;
    alphaSeg=aSeg.*kMid+v2Mid.*dkds;
end

function t = uniformTime(totalTime,Ts)
    t=(0:Ts:totalTime).';
    if isempty(t) || totalTime-t(end)>1e-10
        t=[t;totalTime];
    else
        t(end)=totalTime;
    end
    if numel(t)<2, t=[0;totalTime]; end
end

function raw = emptyRawTrajectory()
    names={'t','x','y','theta','v','omega','curvature','curvatureSlope', ...
        'aTangential','aLateral','alpha','s','primitiveAtSample','phaseTypeAtSample'};
    raw=struct();
    for k=1:numel(names), raw.(names{k})=zeros(0,1); end
end

function opts = defaultOptions()
    opts=struct();
    opts.maxLinearSpeed=2.0;
    opts.maxAngularSpeed=1.0;
    opts.maxTangentialAcceleration=0.5;
    opts.maxAngularAcceleration=1.0;
    opts.maxLateralAcceleration=0.5;
    opts.sampleTime=0.01;
    opts.respectPrimitiveSpeedCaps=true;
    opts.curvatureEpsilon=1e-10;
    opts.minimumSegmentLength=1e-10;
    opts.minimumSpeedSum=1e-10;
    opts.minimumAngleSegment=1e-10;
    opts.rotationPositionTolerance=1e-8;
    opts.rotationAngleTolerance=1e-8;
    opts.joinPositionTolerance=1e-7;
    opts.joinHeadingTolerance=1e-7;
    opts.accelerationTolerance=1e-6;
end

function out = mergeOptions(defaults,supplied)
    out=defaults;
    names=fieldnames(supplied);
    for k=1:numel(names)
        name=names{k};
        if ~isfield(defaults,name)
            error('Unknown time-parameterization option: %s',name);
        end
        out.(name)=supplied.(name);
    end
end

function validateInputs(primitives,pathStates,opts)
    if isempty(primitives), error('selectedPrimitives must not be empty.'); end
    if size(pathStates,2)~=3 || size(pathStates,1)~=numel(primitives)+1
        error('pathStates must have numel(selectedPrimitives)+1 rows and 3 columns.');
    end
    required={'x','y','theta','curvature','action'};
    for k=1:numel(primitives)
        for j=1:numel(required)
            if ~isfield(primitives(k),required{j})
                error('Primitive %d is missing field %s.',k,required{j});
            end
        end
    end
    positive={'maxLinearSpeed','maxAngularSpeed','maxTangentialAcceleration', ...
        'maxAngularAcceleration','maxLateralAcceleration','sampleTime'};
    for k=1:numel(positive)
        v=opts.(positive{k});
        if ~isscalar(v)||~isfinite(v)||v<=0
            error('Option %s must be a positive finite scalar.',positive{k});
        end
    end
end

function validateTrajectory(traj,opts)
    tol=5e-3;
    if any(~isfinite([traj.t;traj.x;traj.y;traj.theta;traj.v;traj.omega]))
        error('Generated trajectory contains NaN or Inf values.');
    end
    if any(diff(traj.t)<=0), error('Generated trajectory time must be strictly increasing.'); end
    if max(abs(traj.v))>opts.maxLinearSpeed+tol
        error('Generated trajectory violates maximum linear velocity.');
    end
    if max(abs(traj.omega))>opts.maxAngularSpeed+tol
        error('Generated trajectory violates maximum angular velocity.');
    end
    if max(abs(traj.aTangential))>opts.maxTangentialAcceleration+tol
        error('Generated trajectory violates tangential acceleration limit.');
    end
    if max(abs(traj.alpha))>opts.maxAngularAcceleration+tol
        error('Generated trajectory violates angular acceleration limit.');
    end
    if max(abs(traj.aLateral))>opts.maxLateralAcceleration+tol
        error('Generated trajectory violates lateral acceleration limit.');
    end
    if abs(traj.v(1))>1e-8 || abs(traj.v(end))>1e-8
        error('Trajectory must start and end at zero translational speed.');
    end
    % Angular velocity is also zero at the beginning and end of every
    % in-place rotation phase; phase construction enforces this explicitly.
end
