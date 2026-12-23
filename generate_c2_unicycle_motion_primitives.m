function [primitives, cfg] = generate_c2_unicycle_motion_primitives(baseMatPath, outputDir, showPlot)
%GENERATE_C2_UNICYCLE_MOTION_PRIMITIVES
% Build a differential-drive motion library whose curved primitives have
% zero geometric curvature at both endpoints.
%
% The library contains:
%   32 base primitives (forward, reverse, rotate left/right)
%   64 curved primitives (8 headings x 2 travel directions x 2 turn
%       directions x 2 lattice-displacement variants)
%   96 primitives total.
%
% The curved primitives are cubic Bezier curves with P1=P2 at the
% intersection of the start/end tangent lines. This construction gives:
%   * exact lattice-aligned endpoint positions;
%   * exact lattice-aligned endpoint headings;
%   * tangent alignment with the robot's direction of travel;
%   * zero geometric curvature at the start and end;
%   * monotonic heading change for +/-45 degree turns.
%
% Usage:
%   [primitives,cfg] = generate_c2_unicycle_motion_primitives;
%   [primitives,cfg] = generate_c2_unicycle_motion_primitives( ...
%       baseMatPath, outputDir, false);
%
% The MAT library is always saved. A PNG diagnostic is created when
% showPlot is true.
%
% The primitives describe feasible geometric motions. Velocity profiling
% and closed-loop tracking are handled by separate functions.

    projectDir = fileparts(mfilename('fullpath'));
    if isempty(projectDir), projectDir = pwd; end
    if nargin < 1 || isempty(baseMatPath)
        baseMatPath = fullfile(projectDir,'data','unicycle_motion_primitives.mat');
    end
    if ~isfile(baseMatPath)
        error(['Cannot find starter library: %s\n' ...
            'Place unicycle_motion_primitives.mat in the Current Folder ' ...
            'or pass its full path.'],baseMatPath);
    end
    if nargin < 2 || isempty(outputDir)
        outputDir = fullfile(projectDir,'output');
    end
    if nargin < 3 || isempty(showPlot)
        showPlot = true;
    end
    if ~(isscalar(showPlot) && (islogical(showPlot) || isnumeric(showPlot)))
        error('showPlot must be a scalar logical value.');
    end
    showPlot = logical(showPlot);
    if ~isfolder(outputDir), mkdir(outputDir); end

    loaded = load(baseMatPath,'primitives','cfg');
    if ~isfield(loaded,'primitives') || ~isfield(loaded,'cfg')
        error('Starter MAT file must contain variables named primitives and cfg.');
    end
    primitives = loaded.primitives;
    cfg = loaded.cfg;

    requiredCfg = {'gridResolution','headingResolution','simulationStep', ...
        'primitiveSpeed','maxLinearVelocity','maxAngularVelocity'};
    for i = 1:numel(requiredCfg)
        if ~isfield(cfg,requiredCfg{i})
            error('Starter cfg is missing field "%s".',requiredCfg{i});
        end
    end

    h = double(cfg.gridResolution);
    dTheta = double(cfg.headingResolution);
    nHeading = round(2*pi/dTheta);
    if abs(nHeading*dTheta-2*pi) > 1e-8
        error('headingResolution must divide 2*pi exactly.');
    end

    % Keep the curved angular-rate command below the model limit.
    cfg.c2CurvedSpeedMax = double(cfg.primitiveSpeed);
    cfg.c2AngularSafetyFactor = 0.80;
    cfg.c2SamplingStep = double(cfg.simulationStep);
    cfg.c2EndpointCurvatureTolerance = 1e-8;
    cfg.motionPrimitiveLibraryVersion = 'endpoint_zero_curvature_c2_v1';
    cfg.numBasePrimitives = numel(primitives);

    if isempty(primitives)
        error('The starter primitive library is empty.');
    end

    % Add common metadata/profile fields to every starter primitive.
    for i = 1:numel(primitives)
        primitives(i).vProfile = double(primitives(i).vCommand).* ...
            ones(size(primitives(i).time));
        primitives(i).omegaProfile = double(primitives(i).omegaCommand).* ...
            ones(size(primitives(i).time));
        primitives(i).curvature = zeros(size(primitives(i).time));
        primitives(i).arcLength = sum(hypot(diff(double(primitives(i).x(:))), ...
            diff(double(primitives(i).y(:)))));
        primitives(i).maxAbsCurvature = 0;
        primitives(i).maxAbsOmega = max(abs(primitives(i).omegaProfile));
        primitives(i).primitiveType = 'base';
        primitives(i).turnDirection = 'none';
        primitives(i).turnDirectionSign = 0;
        primitives(i).shapeVariant = 'base';
        primitives(i).controlPoints = nan(4,2);
    end

    %% Generate endpoint-curvature-zero curved primitives.
    travelSigns = [1,-1];
    turnSigns = [1,-1];
    shapeNames = {'short_c2','long_c2'};
    addedCount = 0;

    for startBin = 0:nHeading-1
        theta0 = startBin*dTheta;

        for travelIndex = 1:numel(travelSigns)
            travelSign = travelSigns(travelIndex);
            if travelSign > 0
                travelName = 'forward';
                pathHeading0 = theta0;
            else
                travelName = 'reverse';
                pathHeading0 = theta0+pi;
            end

            for turnIndex = 1:numel(turnSigns)
                turnSign = turnSigns(turnIndex);
                deltaHeading = turnSign*dTheta;
                endBin = mod(startBin+turnSign,nHeading);
                theta1 = theta0+deltaHeading;
                pathHeading1 = pathHeading0+deltaHeading;

                offsets = findTwoGridOffsetsInWedge( ...
                    pathHeading0,deltaHeading,12,deg2rad(3));

                for shapeIndex = 1:2
                    gridOffset = offsets(shapeIndex,:);
                    endpoint = h*gridOffset;
                    p = makeC2Primitive(primitives(1),startBin,endBin, ...
                        theta0,theta1,pathHeading0,pathHeading1,endpoint, ...
                        gridOffset,travelSign,turnSign,shapeNames{shapeIndex}, ...
                        travelName,h,cfg);
                    primitives(end+1,1) = p; %#ok<AGROW>
                    addedCount = addedCount+1;
                end
            end
        end
    end

    cfg.numCurvedPrimitives = addedCount;
    cfg.numTotalPrimitives = numel(primitives);
    cfg.c2ShapeVariants = shapeNames;

    %% Validate endpoints, endpoint curvature and command limits.
    curvedIndices = find(strcmp({primitives.primitiveType},'curved'));
    maxEndpointCurvature = 0;
    maxCurvedSpeed = 0;
    maxCurvedOmega = 0;
    maxCurvedAbsCurvature = 0;

    for idx = curvedIndices
        p = primitives(idx);
        endCells = double(p.endState(1:2))/h;
        if any(abs(endCells-round(endCells)) > 1e-8)
            error('Primitive %s does not end on the Cartesian lattice.',p.id);
        end
        endTheta = mod(double(p.endState(3)),2*pi);
        expectedTheta = double(p.endHeadingBin)*dTheta;
        angleError = abs(atan2(sin(endTheta-expectedTheta),cos(endTheta-expectedTheta)));
        if angleError > 1e-8
            error('Primitive %s does not end on its heading bin.',p.id);
        end

        endpointCurv = max(abs([p.curvature(1),p.curvature(end)]));
        maxEndpointCurvature = max(maxEndpointCurvature,endpointCurv);
        if endpointCurv > cfg.c2EndpointCurvatureTolerance
            error('Primitive %s has nonzero endpoint curvature %.3g.',p.id,endpointCurv);
        end
        if max(abs(p.vProfile)) > cfg.maxLinearVelocity+1e-9
            error('Primitive %s exceeds linear velocity limit.',p.id);
        end
        if max(abs(p.omegaProfile)) > cfg.maxAngularVelocity+1e-6
            error('Primitive %s exceeds angular velocity limit.',p.id);
        end
        headingProgress = diff(p.theta).*sign(p.turnDirectionSign);
        if any(headingProgress < -1e-6)
            error('Primitive %s has non-monotonic body heading.',p.id);
        end

        maxCurvedSpeed = max(maxCurvedSpeed,max(abs(p.vProfile)));
        maxCurvedOmega = max(maxCurvedOmega,max(abs(p.omegaProfile)));
        maxCurvedAbsCurvature = max(maxCurvedAbsCurvature,p.maxAbsCurvature);
    end

    if addedCount ~= 64 || numel(primitives) ~= 96
        error('Expected 64 curved and 96 total primitives; generated %d and %d.', ...
            addedCount,numel(primitives));
    end

    matPath = fullfile(outputDir,'unicycle_motion_primitives_c2.mat');
    save(matPath,'primitives','cfg','-v7');

    fprintf('\nC2 motion primitive library generated successfully.\n');
    fprintf('  Base primitives:              %d\n',cfg.numBasePrimitives);
    fprintf('  Curved primitives:            %d\n',cfg.numCurvedPrimitives);
    fprintf('  Total primitives:             %d\n',cfg.numTotalPrimitives);
    fprintf('  Maximum endpoint curvature:   %.3e 1/m\n',maxEndpointCurvature);
    fprintf('  Maximum curved |v|:           %.3f m/s\n',maxCurvedSpeed);
    fprintf('  Maximum curved |omega|:       %.3f rad/s\n',maxCurvedOmega);
    fprintf('  Maximum curved |curvature|:   %.3f 1/m\n',maxCurvedAbsCurvature);

    if showPlot
        fig = plotC2Library(primitives,cfg);
        pngPath = fullfile(outputDir,'unicycle_motion_primitives_c2.png');
        try
            exportgraphics(fig,pngPath,'Resolution',200);
        catch
            set(fig,'PaperPositionMode','auto');
            print(fig,pngPath,'-dpng','-r200');
        end
        if isgraphics(fig), close(fig); end
        fprintf('  Saved MAT: %s\n',matPath);
        fprintf('  Saved PNG: %s\n\n',pngPath);
    else
        fprintf('  Saved MAT: %s\n',matPath);
        fprintf('  Library figure: suppressed (background mode).\n\n');
    end
end

function p = makeC2Primitive(template,startBin,endBin,theta0,theta1, ...
        pathHeading0,pathHeading1,endpoint,gridOffset,travelSign, ...
        turnSign,shapeName,travelName,h,cfg)
%MAKEC2PRIMITIVE Cubic Bezier curve with zero curvature at both endpoints.

    P0 = [0,0];
    P3 = double(endpoint(:).');
    T0 = [cos(pathHeading0),sin(pathHeading0)];
    T1 = [cos(pathHeading1),sin(pathHeading1)];

    % Find C at the intersection of the initial and final tangent lines:
    % C = P0 + a*T0 = P3 - b*T1. Positive a,b place C forward on both rays.
    coefficients = [T0(:),T1(:)]\P3(:);
    a = coefficients(1);
    b = coefficients(2);
    if ~isfinite(a) || ~isfinite(b) || a <= 1e-8 || b <= 1e-8
        error('Tangent-line intersection is not valid for primitive H%02d.',startBin);
    end
    C0 = a*T0;
    C1 = P3-b*T1;
    if norm(C0-C1) > 1e-8
        error('Tangent-line intersection solve failed.');
    end
    C = 0.5*(C0+C1);

    % Cubic Bezier with P1=P2=C. The first/second derivatives at each
    % endpoint are collinear, so geometric curvature is zero at both ends.
    P1 = C;
    P2 = C;
    controlPoints = [P0;P1;P2;P3];

    uDense = linspace(0,1,10001).';
    [~,dBdu,d2Bdu2] = evaluateBezier(uDense,P0,P1,P2,P3);
    speedU = hypot(dBdu(:,1),dBdu(:,2));
    if any(speedU < 1e-10)
        error('Near-zero Bezier derivative in primitive H%02d.',startBin);
    end
    crossDense = dBdu(:,1).*d2Bdu2(:,2)-dBdu(:,2).*d2Bdu2(:,1);
    curvatureDense = crossDense./(speedU.^3);

    dsDense = 0.5*(speedU(1:end-1)+speedU(2:end)).*diff(uDense);
    sDense = [0;cumsum(dsDense)];
    totalLength = sDense(end);
    maxCurvatureDense = max(abs(curvatureDense));
    if ~isfinite(maxCurvatureDense) || maxCurvatureDense <= 0
        error('Invalid curvature in primitive H%02d.',startBin);
    end

    angularLimit = cfg.c2AngularSafetyFactor*cfg.maxAngularVelocity;
    pathSpeed = min(cfg.c2CurvedSpeedMax,angularLimit/maxCurvatureDense);
    if ~isfinite(pathSpeed) || pathSpeed <= 0
        error('Could not select a valid speed for primitive H%02d.',startBin);
    end
    duration = totalLength/pathSpeed;

    % Sample at no more than the original fixed simulation interval.
    nIntervals = max(1,ceil(duration/cfg.c2SamplingStep));
    time = linspace(0,duration,nIntervals+1).';
    sQuery = pathSpeed*time;
    sQuery(1) = 0;
    sQuery(end) = totalLength;
    uQuery = interp1(sDense,uDense,sQuery,'linear');
    uQuery(1) = 0;
    uQuery(end) = 1;

    [B,dB,d2B] = evaluateBezier(uQuery,P0,P1,P2,P3);
    x = B(:,1);
    y = B(:,2);
    x(1) = 0; y(1) = 0;
    x(end) = P3(1); y(end) = P3(2);

    tangentAngle = unwrap(atan2(dB(:,2),dB(:,1)));
    tangentAngle = tangentAngle+(pathHeading0-tangentAngle(1));
    tangentAngle(1) = pathHeading0;
    tangentAngle(end) = pathHeading1;

    if travelSign > 0
        theta = tangentAngle;
    else
        theta = tangentAngle-pi;
    end
    theta(1) = theta0;
    theta(end) = theta1;

    sampleSpeedU = hypot(dB(:,1),dB(:,2));
    crossSample = dB(:,1).*d2B(:,2)-dB(:,2).*d2B(:,1);
    curvature = crossSample./(sampleSpeedU.^3);
    % Enforce the mathematically exact endpoint values against roundoff.
    curvature(1) = 0;
    curvature(end) = 0;
    omegaProfile = curvature*pathSpeed;
    omegaProfile(1) = 0;
    omegaProfile(end) = 0;
    vProfile = travelSign*pathSpeed*ones(size(time));

    if max(abs(omegaProfile)) > cfg.maxAngularVelocity+1e-6
        error('Primitive H%02d exceeds angular velocity limit.',startBin);
    end

    p = template;
    if turnSign > 0, turnName = 'left'; else, turnName = 'right'; end
    p.id = sprintf('H%02d_curve_%s_%s_%s',startBin,travelName,turnName,shapeName);
    p.action = sprintf('curve_%s_%s_%s',travelName,turnName,shapeName);
    p.startHeadingBin = startBin;
    p.endHeadingBin = endBin;
    p.startState = [0,0,mod(theta0,2*pi)];
    p.endState = [P3(1),P3(2),mod(theta1,2*pi)];
    p.gridOffset = double(gridOffset(:).');
    p.time = time;
    p.x = x;
    p.y = y;
    p.theta = theta;
    p.vCommand = travelSign*pathSpeed;
    p.omegaCommand = turnSign*abs(theta1-theta0)/duration;
    p.duration = duration;
    p.vProfile = vProfile;
    p.omegaProfile = omegaProfile;
    p.curvature = curvature;
    p.arcLength = sum(hypot(diff(x),diff(y)));
    p.maxAbsCurvature = max(abs(curvature));
    p.maxAbsOmega = max(abs(omegaProfile));
    p.primitiveType = 'curved';
    p.turnDirection = turnName;
    p.turnDirectionSign = turnSign;
    p.shapeVariant = shapeName;
    p.controlPoints = controlPoints;

    if norm(p.endState(1:2)-h*double(gridOffset(:).')) > 1e-8
        error('Primitive endpoint does not match lattice offset.');
    end
end

function offsets = findTwoGridOffsetsInWedge(theta0,delta,maxCells,angleMargin)
%FINDTWOGRIDOFFSETSINWEDGE Return two distinct, short integer lattice vectors.
    t0 = [cos(theta0),sin(theta0)];
    theta1 = theta0+delta;
    t1 = [cos(theta1),sin(theta1)];
    candidates = zeros(0,5);

    for ix = -maxCells:maxCells
        for iy = -maxCells:maxCells
            if ix == 0 && iy == 0, continue; end
            candidateAngle = atan2(iy,ix);
            relativeAngle = atan2(sin(candidateAngle-theta0), ...
                                  cos(candidateAngle-theta0));
            if delta > 0
                inside = relativeAngle > angleMargin && ...
                    relativeAngle < delta-angleMargin;
            else
                inside = relativeAngle < -angleMargin && ...
                    relativeAngle > delta+angleMargin;
            end
            if ~inside, continue; end
            vec = [ix,iy];
            if dot(vec,t0) <= 0 || dot(vec,t1) <= 0, continue; end
            distance = hypot(ix,iy);
            midpointError = abs(relativeAngle-delta/2);
            manhattanLength = abs(ix)+abs(iy);
            candidates(end+1,:) = [distance,midpointError, ...
                manhattanLength,ix,iy]; %#ok<AGROW>
        end
    end

    if size(candidates,1) < 2
        error('Could not find two grid endpoints inside the turn wedge.');
    end
    candidates = sortrows(candidates,[1,2,3]);
    offsets = candidates(1:2,4:5);
    if isequal(offsets(1,:),offsets(2,:))
        error('The two curve variants have duplicate grid offsets.');
    end
end

function [B,dB,d2B] = evaluateBezier(u,P0,P1,P2,P3)
    u = double(u(:));
    v = 1-u;
    B = bsxfun(@times,v.^3,P0)+ ...
        bsxfun(@times,3*v.^2.*u,P1)+ ...
        bsxfun(@times,3*v.*u.^2,P2)+ ...
        bsxfun(@times,u.^3,P3);
    dB = bsxfun(@times,3*v.^2,(P1-P0))+ ...
        bsxfun(@times,6*v.*u,(P2-P1))+ ...
        bsxfun(@times,3*u.^2,(P3-P2));
    d2B = bsxfun(@times,6*v,(P2-2*P1+P0))+ ...
        bsxfun(@times,6*u,(P3-2*P2+P1));
end

function fig = plotC2Library(primitives,cfg)
    fig = figure('Color','w','Name','Zero-endpoint-curvature motion primitives');
    ax1 = subplot(1,2,1);
    hold(ax1,'on'); grid(ax1,'on'); axis(ax1,'equal');
    ax1.TickLabelInterpreter = 'latex';
    xlabel(ax1,'$x$ (m)','Interpreter','latex');
    ylabel(ax1,'$y$ (m)','Interpreter','latex');
    title(ax1,'Heading-0 forward curved primitives','Interpreter','latex');

    indices = find([primitives.startHeadingBin] == 0);
    for idx = indices
        p = primitives(idx);
        if strcmp(p.primitiveType,'base') && ...
                ~strcmp(p.action,'forward') && ~strcmp(p.action,'reverse')
            continue;
        end
        if strcmp(p.primitiveType,'curved') && contains(p.action,'reverse')
            continue;
        end
        if strcmp(p.primitiveType,'curved')
            if contains(p.shapeVariant,'short')
                ls = '-'; lw = 1.8;
            else
                ls = '--'; lw = 1.8;
            end
        else
            ls = ':'; lw = 1.4;
        end
        plot(ax1,p.x,p.y,'LineStyle',ls,'LineWidth',lw, ...
            'DisplayName',strrep(p.action,'_',' '));
    end
    plot(ax1,0,0,'ko','MarkerFaceColor','k','HandleVisibility','off');
    legend(ax1,'Location','best','Interpreter','latex');

    ax2 = subplot(1,2,2);
    hold(ax2,'on'); grid(ax2,'on');
    ax2.TickLabelInterpreter = 'latex';
    xlabel(ax2,'Normalized path parameter','Interpreter','latex');
    ylabel(ax2,'Curvature ($\mathrm{m}^{-1}$)','Interpreter','latex');
    title(ax2,'Curvature profiles (heading-0 forward curves)','Interpreter','latex');
    curveIndices = indices(arrayfun(@(i) strcmp(primitives(i).primitiveType,'curved') && ...
        contains(primitives(i).action,'forward'),indices));
    for idx = curveIndices
        p = primitives(idx);
        tau = linspace(0,1,numel(p.curvature));
        plot(ax2,tau,p.curvature,'LineWidth',1.4, ...
            'DisplayName',strrep(p.action,'_',' '));
    end
    yline(ax2,0,':','HandleVisibility','off');
    legend(ax2,'Location','best','Interpreter','latex');
    sgtitle(fig,sprintf('C2 endpoint-curvature library: %d primitives',numel(primitives)), ...
        'Interpreter','latex');
end
