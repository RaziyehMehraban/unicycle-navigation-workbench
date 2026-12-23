function result = lattice_astar_multiobjective(lattice, startState, goalState, weights)
%LATTICE_ASTAR_MULTIOBJECTIVE A* with obstacle, curvature and smoothness costs.
%
% result = lattice_astar_multiobjective(lattice,startState,goalState)
% result = lattice_astar_multiobjective(lattice,startState,goalState,weights)
%
% The search state includes the incoming primitive as well as the lattice
% node so transition-dependent curvature costs are evaluated consistently.
%
% The result includes the selected node sequence, primitive indices, path
% states, path metrics, and a cost breakdown.
%
% Default weights are initial tuning values, not a proven optimum:
%   lengthWeight          = 1.0
%   obstacleWeight        = 2.0
%   clearanceTarget       = 0.40 m beyond the already-inflated obstacle
%   curvatureWeight       = 0.10
%   curvatureReference    = 1.0 1/m
%   smoothnessWeight      = 0.18
%   curvatureJumpReference= 1.0 1/m
%   penalizeInitialCurvature = true
%   penalizeTerminalCurvature = true
%
% All added penalties are non-negative. The heuristic is lengthWeight times
% Euclidean distance, which remains an admissible lower bound because every
% primitive's arc length is at least its endpoint displacement.

    if nargin < 4 || isempty(weights)
        weights = struct();
    end
    weights = mergeWeights(weights);

    if ~isfield(lattice,'primitives') || ~isfield(lattice,'successors') || ...
            ~isfield(lattice,'edgePrimitiveIndices') || ~isfield(lattice,'nodes')
        error('The lattice is missing required graph or primitive fields.');
    end
    if ~isfield(lattice,'env')
        error('The lattice must contain lattice.env for clearance evaluation.');
    end

    env = lattice.env;
    primitives = lattice.primitives;
    nPrimitives = numel(primitives);
    nNodes = lattice.numNodes;

    startNodeId = stateToNodeId(startState,lattice,'startState');
    goalNodeId = stateToNodeId(goalState,lattice,'goalState');

    % Expanded search state: block 0 = no incoming primitive; block p =
    % incoming primitive p. Each block contains all lattice node IDs.
    nSearchStates = nNodes*(nPrimitives+1);
    startSearchId = startNodeId;  % incoming primitive index = 0

    gScore = inf(nSearchStates,1);
    fScore = inf(nSearchStates,1);
    parentState = zeros(nSearchStates,1,'uint32');
    isOpen = false(nSearchStates,1);
    isClosed = false(nSearchStates,1);

    gScore(startSearchId) = 0;
    fScore(startSearchId) = heuristic(lattice.nodes(startNodeId,:), ...
        goalState,weights.lengthWeight);
    openList = startSearchId;
    isOpen(startSearchId) = true;

    % Primitive edge base-cost cache. An edge's distance, obstacle and
    % curvature costs depend on its source node and primitive, but not on
    % which primitive arrived at that source node.
    edgeCostCache = cell(nNodes,1);

    expandedNodes = 0;
    bestGoalCost = inf;
    bestGoalSearchId = 0;

    while ~isempty(openList)
        [minimumOpenF,localIndex] = min(fScore(openList));

        % Since the heuristic is admissible and terminal cost is nonnegative,
        % no remaining open state can improve an already-found goal solution.
        if isfinite(bestGoalCost) && minimumOpenF >= bestGoalCost-1e-12
            break;
        end

        currentSearchId = openList(localIndex);
        openList(localIndex) = [];
        isOpen(currentSearchId) = false;

        if isClosed(currentSearchId)
            continue;
        end
        isClosed(currentSearchId) = true;

        currentNodeId = mod(currentSearchId-1,nNodes)+1;
        previousPrimitiveIdx = floor((currentSearchId-1)/nNodes);

        % A goal may be reached with different incoming curvatures. Include
        % the cost of bringing the terminal curvature back to zero (stop).
        if currentNodeId == goalNodeId
            terminalCost = 0;
            if weights.penalizeTerminalCurvature && previousPrimitiveIdx > 0
                kappaEnd = primitiveCurvatureValue( ...
                    primitives(previousPrimitiveIdx),'end');
                terminalCost = weights.smoothnessWeight * ...
                    (kappaEnd/weights.curvatureJumpReference)^2;
            end

            candidateGoalCost = gScore(currentSearchId)+terminalCost;
            if candidateGoalCost < bestGoalCost
                bestGoalCost = candidateGoalCost;
                bestGoalSearchId = currentSearchId;
            end
            % Do not expand beyond the goal.
            continue;
        end

        expandedNodes = expandedNodes+1;
        nextIds = double(lattice.successors{currentNodeId}(:));
        nextPrimitiveIndices = double( ...
            lattice.edgePrimitiveIndices{currentNodeId}(:));

        if isempty(nextIds)
            continue;
        end

        if isempty(edgeCostCache{currentNodeId})
            edgeCostCache{currentNodeId} = nan(numel(nextIds),1);
        end
        localEdgeCosts = edgeCostCache{currentNodeId};

        currentState = lattice.nodes(currentNodeId,:);
        previousKappa = 0;
        if previousPrimitiveIdx > 0
            previousKappa = primitiveCurvatureValue( ...
                primitives(previousPrimitiveIdx),'end');
        end

        for edgeIdx = 1:numel(nextIds)
            nextNodeId = nextIds(edgeIdx);
            primitiveIdx = nextPrimitiveIndices(edgeIdx);

            % Precompute the primitive's node-dependent cost once.
            if isnan(localEdgeCosts(edgeIdx))
                metrics = primitiveBaseMetrics(primitives(primitiveIdx), ...
                    currentState(1:2),env,lattice,weights);
                localEdgeCosts(edgeIdx) = metrics.totalBaseCost;
            end
            baseEdgeCost = localEdgeCosts(edgeIdx);
            if ~isfinite(baseEdgeCost)
                continue;
            end

            % Transition cost depends on the incoming and outgoing primitives.
            nextKappa = primitiveCurvatureValue( ...
                primitives(primitiveIdx),'start');
            if previousPrimitiveIdx == 0 && ~weights.penalizeInitialCurvature
                smoothnessCost = 0;
            else
                smoothnessCost = weights.smoothnessWeight * ...
                    ((nextKappa-previousKappa)/ ...
                     weights.curvatureJumpReference)^2;
            end

            tentativeG = gScore(currentSearchId)+baseEdgeCost+smoothnessCost;

            % The new search-state block is identified by the incoming
            % primitive selected for this edge.
            nextSearchId = primitiveIdx*nNodes+nextNodeId;

            if isClosed(nextSearchId)
                continue;
            end

            if tentativeG < gScore(nextSearchId)-1e-12
                parentState(nextSearchId) = uint32(currentSearchId);
                gScore(nextSearchId) = tentativeG;
                fScore(nextSearchId) = tentativeG + heuristic( ...
                    lattice.nodes(nextNodeId,:),goalState,weights.lengthWeight);

                if ~isOpen(nextSearchId)
                    openList(end+1) = nextSearchId; %#ok<AGROW>
                    isOpen(nextSearchId) = true;
                end
            end
        end

        edgeCostCache{currentNodeId} = localEdgeCosts;
    end

    result = struct();
    result.success = bestGoalSearchId > 0;
    result.expandedNodes = expandedNodes;
    result.startNodeId = startNodeId;
    result.goalNodeId = goalNodeId;
    result.totalCost = inf;
    result.pathNodeIds = zeros(0,1);
    result.pathStates = zeros(0,3);
    result.primitiveIndices = zeros(0,1);
    result.reason = '';
    result.weights = weights;

    if bestGoalSearchId == 0
        result.reason = 'No collision-free path was found in the expanded lattice.';
        fprintf('Multi-objective A* failed: %s Expanded states: %d.\n', ...
            result.reason,expandedNodes);
        return;
    end

    %% Reconstruct path in the expanded (node, incoming primitive) graph.
    reverseNodeIds = zeros(0,1);
    reversePrimitiveIndices = zeros(0,1);
    cursor = bestGoalSearchId;

    while true
        nodeId = mod(cursor-1,nNodes)+1;
        incomingPrimitiveIdx = floor((cursor-1)/nNodes);
        reverseNodeIds(end+1,1) = nodeId; %#ok<AGROW>

        if cursor == startSearchId
            break;
        end
        if incomingPrimitiveIdx <= 0
            error('Path reconstruction failed: missing incoming primitive.');
        end

        reversePrimitiveIndices(end+1,1) = incomingPrimitiveIdx; %#ok<AGROW>
        previousSearchId = double(parentState(cursor));
        if previousSearchId == 0
            error('Path reconstruction failed: missing parent search state.');
        end
        cursor = previousSearchId;
    end

    pathNodeIds = flipud(reverseNodeIds);
    primitiveIndices = flipud(reversePrimitiveIndices);

    result.pathNodeIds = pathNodeIds;
    result.pathStates = lattice.nodes(pathNodeIds,:);
    result.primitiveIndices = primitiveIndices;
    result.reason = 'Path found.';

    %% Recalculate a transparent cost breakdown for the selected path.
    nSegments = numel(primitiveIndices);
    segmentTemplate = struct( ...
        'primitiveIndex',0, ...
        'action','', ...
        'length',0, ...
        'minimumClearance',inf, ...
        'obstacleCost',0, ...
        'curvatureCost',0, ...
        'rotationCost',0, ...
        'reverseCost',0, ...
        'smoothnessCost',0, ...
        'totalCost',0);
    segmentCosts = repmat(segmentTemplate,nSegments,1);

    totalLength = 0;
    totalObstacleCost = 0;
    totalCurvatureCost = 0;
    totalRotationCost = 0;
    totalReverseCost = 0;
    totalSmoothnessCost = 0;
    allMinimumClearances = inf(nSegments,1);
    allMaximumCurvatures = zeros(nSegments,1);
    curvatureJumps = zeros(max(nSegments-1,0),1);

    previousKappa = 0;
    for seg = 1:nSegments
        primitiveIdx = primitiveIndices(seg);
        p = primitives(primitiveIdx);
        sourceState = result.pathStates(seg,:);
        m = primitiveBaseMetrics(p,sourceState(1:2),env,lattice,weights);

        currentKappaStart = primitiveCurvatureValue(p,'start');
        currentKappaEnd = primitiveCurvatureValue(p,'end');
        if seg == 1 && ~weights.penalizeInitialCurvature
            smoothnessCost = 0;
        else
            smoothnessCost = weights.smoothnessWeight * ...
                ((currentKappaStart-previousKappa)/ ...
                 weights.curvatureJumpReference)^2;
        end

        segmentCosts(seg).primitiveIndex = primitiveIdx;
        segmentCosts(seg).action = char(p.action);
        segmentCosts(seg).length = m.pathLength;
        segmentCosts(seg).minimumClearance = m.minimumClearance;
        segmentCosts(seg).obstacleCost = weights.obstacleWeight*m.obstacleIntegral;
        segmentCosts(seg).curvatureCost = weights.curvatureWeight*m.curvatureIntegral;
        segmentCosts(seg).rotationCost = m.rotationCost;
        segmentCosts(seg).reverseCost = m.reverseCost;
        segmentCosts(seg).smoothnessCost = smoothnessCost;
        segmentCosts(seg).totalCost = m.totalBaseCost+smoothnessCost;

        totalLength = totalLength+m.pathLength;
        totalObstacleCost = totalObstacleCost+segmentCosts(seg).obstacleCost;
        totalCurvatureCost = totalCurvatureCost+segmentCosts(seg).curvatureCost;
        totalRotationCost = totalRotationCost+m.rotationCost;
        totalReverseCost = totalReverseCost+m.reverseCost;
        totalSmoothnessCost = totalSmoothnessCost+smoothnessCost;
        allMinimumClearances(seg) = m.minimumClearance;
        allMaximumCurvatures(seg) = m.maxAbsCurvature;

        if seg > 1
            curvatureJumps(seg-1) = abs(currentKappaStart-previousKappa);
        end
        previousKappa = currentKappaEnd;
    end

    startSmoothnessCost = 0;
    if nSegments > 0 && weights.penalizeInitialCurvature
        firstKappa = primitiveCurvatureValue(primitives(primitiveIndices(1)),'start');
        startSmoothnessCost = weights.smoothnessWeight * ...
            (firstKappa/weights.curvatureJumpReference)^2;
        % The first edge's search transition already included this term.
        % It is included above in segmentCosts; keep this field for reporting only.
    end

    terminalSmoothnessCost = 0;
    if nSegments > 0 && weights.penalizeTerminalCurvature
        terminalKappa = primitiveCurvatureValue(primitives(primitiveIndices(end)),'end');
        terminalSmoothnessCost = weights.smoothnessWeight * ...
            (terminalKappa/weights.curvatureJumpReference)^2;
    end

    % The segment loop includes the start transition from zero curvature.
    % Add only the terminal stop penalty separately.
    totalSmoothnessCost = totalSmoothnessCost+terminalSmoothnessCost;
    result.totalLength = totalLength;
    result.minimumClearance = min(allMinimumClearances);
    if isempty(allMaximumCurvatures)
        result.maximumCurvature = 0;
    else
        result.maximumCurvature = max(allMaximumCurvatures);
    end
    result.curvatureJumps = curvatureJumps;
    result.maximumCurvatureJump = max([0;curvatureJumps]);
    result.segmentCosts = segmentCosts;
    smoothnessIncludingInitial = totalSmoothnessCost-terminalSmoothnessCost;
    interPrimitiveSmoothness = max(0, ...
        smoothnessIncludingInitial-startSmoothnessCost);
    result.costBreakdown = struct( ...
        'length',weights.lengthWeight*totalLength, ...
        'obstacle',totalObstacleCost, ...
        'curvature',totalCurvatureCost, ...
        'rotation',totalRotationCost, ...
        'reverse',totalReverseCost, ...
        'initialSmoothness',startSmoothnessCost, ...
        'interPrimitiveSmoothness',interPrimitiveSmoothness, ...
        'terminalSmoothness',terminalSmoothnessCost, ...
        'total',bestGoalCost);
    result.totalCost = bestGoalCost;

    fprintf(['Multi-objective A* found a path: %d transitions, cost %.3f, ' ...
        'expanded %d search states.\n'],nSegments,result.totalCost,expandedNodes);
    fprintf('  Length: %.3f m | minimum clearance: %.3f m | max |curvature|: %.3f 1/m\n', ...
        result.totalLength,result.minimumClearance,result.maximumCurvature);
end

function weights = mergeWeights(userWeights)
%MERGEWEIGHTS Fill and validate the tunable objective parameters.
    defaults = struct( ...
        'lengthWeight',1.0, ...
        'obstacleWeight',2.0, ...
        'clearanceTarget',0.40, ...
        'curvatureWeight',0.10, ...
        'curvatureReference',1.0, ...
        'smoothnessWeight',0.18, ...
        'curvatureJumpReference',1.0, ...
        'penalizeInitialCurvature',true, ...
        'penalizeTerminalCurvature',true);

    if ~isstruct(userWeights) || ~isscalar(userWeights)
        error('weights must be a scalar struct.');
    end
    weights = defaults;
    suppliedNames = fieldnames(userWeights);
    for i = 1:numel(suppliedNames)
        name = suppliedNames{i};
        if ~isfield(defaults,name)
            error('Unknown weight option "%s".',name);
        end
        weights.(name) = userWeights.(name);
    end

    nonnegativeFields = {'lengthWeight','obstacleWeight','curvatureWeight','smoothnessWeight'};
    for i = 1:numel(nonnegativeFields)
        value = weights.(nonnegativeFields{i});
        if ~isnumeric(value) || ~isscalar(value) || ~isfinite(value) || value < 0
            error('%s must be a finite nonnegative scalar.',nonnegativeFields{i});
        end
    end
    if weights.lengthWeight <= 0
        error('lengthWeight must be strictly positive to preserve the heuristic lower bound.');
    end

    positiveFields = {'clearanceTarget','curvatureReference','curvatureJumpReference'};
    for i = 1:numel(positiveFields)
        value = weights.(positiveFields{i});
        if ~isnumeric(value) || ~isscalar(value) || ~isfinite(value) || value <= 0
            error('%s must be a finite positive scalar.',positiveFields{i});
        end
    end
    if ~islogical(weights.penalizeInitialCurvature) || ~isscalar(weights.penalizeInitialCurvature) || ...
       ~islogical(weights.penalizeTerminalCurvature) || ~isscalar(weights.penalizeTerminalCurvature)
        error('penalizeInitialCurvature and penalizeTerminalCurvature must be logical scalars.');
    end
end

function metrics = primitiveBaseMetrics(p,sourceXY,env,lattice,weights)
%PRIMITIVEBASEMETRICS Cost of one primitive at one translated lattice node.
    px = double(p.x(:));
    py = double(p.y(:));
    if numel(px) ~= numel(py) || isempty(px)
        error('Primitive %s has invalid x/y trajectory samples.',char(p.action));
    end
    worldX = sourceXY(1)+px;
    worldY = sourceXY(2)+py;
    ds = hypot(diff(px),diff(py));
    pathLength = sum(ds);

    % Signed clearance from the robot centre to the already-inflated obstacles.
    sampleClearance = inf(size(worldX));
    if ~isempty(env.obstacles)
        inflation = env.robotRadius+env.safetyMargin;
        for oi = 1:size(env.obstacles,1)
            obstacleClearance = hypot(worldX-env.obstacles(oi,1), ...
                worldY-env.obstacles(oi,2)) - (env.obstacles(oi,3)+inflation);
            sampleClearance = min(sampleClearance,obstacleClearance);
        end
    end
    minimumClearance = min(sampleClearance);

    % The lattice builder should already have rejected colliding edges. This
    % second check protects the objective calculation from inconsistent data.
    if minimumClearance < -1e-8
        totalBaseCost = inf;
        obstacleIntegral = inf;
    else
        if isempty(ds)
            obstacleIntegral = 0;
        else
            conservativeMidClearance = min(sampleClearance(1:end-1), ...
                sampleClearance(2:end));
            clearanceViolation = max(0, ...
                (weights.clearanceTarget-conservativeMidClearance) ./ weights.clearanceTarget);
            obstacleIntegral = sum(ds.*clearanceViolation.^2);
        end
        totalBaseCost = weights.lengthWeight*pathLength + ...
            weights.obstacleWeight*obstacleIntegral;
    end

    % Curvature cost is integrated along distance, so stationary rotations
    % do not accumulate a fictitious curvature penalty.
    if isfield(p,'curvature') && numel(p.curvature) == numel(px)
        kappa = double(p.curvature(:));
        kappa(~isfinite(kappa)) = 0;
    else
        kappa = zeros(size(px));
    end
    if isempty(ds)
        curvatureIntegral = 0;
    else
        kappaMid = 0.5*(kappa(1:end-1)+kappa(2:end));
        curvatureIntegral = sum(ds.*(kappaMid/weights.curvatureReference).^2);
    end
    curvatureCost = weights.curvatureWeight*curvatureIntegral;
    totalBaseCost = totalBaseCost+curvatureCost;

    actionName = lower(char(p.action));
    rotationCost = 0;
    reverseCost = 0;
    if contains(actionName,'rotate')
        rotationAngle = abs(double(p.omegaCommand)*double(p.duration));
        rotationPenalty = 0;
        if isfield(env,'rotationPenalty')
            rotationPenalty = double(env.rotationPenalty);
        end
        rotationCost = rotationPenalty*(rotationAngle/lattice.headingResolution);
    elseif contains(actionName,'reverse')
        reversePenalty = 0;
        if isfield(env,'reversePenalty')
            reversePenalty = double(env.reversePenalty);
        end
        reverseCost = reversePenalty;
    end
    totalBaseCost = totalBaseCost+rotationCost+reverseCost;

    if isfield(p,'maxAbsCurvature') && isfinite(p.maxAbsCurvature)
        maxAbsCurvature = double(p.maxAbsCurvature);
    else
        maxAbsCurvature = max(abs(kappa));
    end

    metrics = struct('pathLength',pathLength, ...
        'minimumClearance',minimumClearance, ...
        'obstacleIntegral',obstacleIntegral, ...
        'curvatureIntegral',curvatureIntegral, ...
        'rotationCost',rotationCost, ...
        'reverseCost',reverseCost, ...
        'maxAbsCurvature',maxAbsCurvature, ...
        'totalBaseCost',totalBaseCost);
end

function value = primitiveCurvatureValue(p,whichEnd)
%PRIMITIVECURVATUREVALUE Read signed curvature at a primitive endpoint.
    if ~isfield(p,'curvature') || isempty(p.curvature)
        value = 0;
        return;
    end
    kappa = double(p.curvature(:));
    kappa = kappa(isfinite(kappa));
    if isempty(kappa)
        value = 0;
    elseif strcmpi(whichEnd,'start')
        value = kappa(1);
    else
        value = kappa(end);
    end
end

function h = heuristic(nodeState,goalState,lengthWeight)
%HEURISTIC Admissible lower bound on remaining weighted path length.
    h = lengthWeight*hypot(nodeState(1)-goalState(1), ...
                           nodeState(2)-goalState(2));
end

function nodeId = stateToNodeId(state,lattice,stateName)
%STATETONODEID Convert a [x y theta] state to an exact lattice node ID.
    if numel(state) ~= 3
        error('%s must contain [x y theta].',stateName);
    end
    state = double(state(:).');
    h = lattice.gridResolution;
    dTheta = lattice.headingResolution;

    ix = round((state(1)-lattice.xGrid(1))/h)+1;
    iy = round((state(2)-lattice.yGrid(1))/h)+1;
    if ix < 1 || ix > numel(lattice.xGrid) || iy < 1 || iy > numel(lattice.yGrid)
        error('%s position lies outside the lattice map.',stateName);
    end
    if abs(lattice.xGrid(ix)-state(1)) > 1e-8 || ...
       abs(lattice.yGrid(iy)-state(2)) > 1e-8
        error('%s position must lie on the %.3f m lattice grid.',stateName,h);
    end

    thetaWrapped = mod(state(3),2*pi);
    headingBin = round(thetaWrapped/dTheta);
    if headingBin >= lattice.nHeading
        headingBin = 0;
    end
    expectedTheta = headingBin*dTheta;
    angleError = abs(atan2(sin(thetaWrapped-expectedTheta), ...
                           cos(thetaWrapped-expectedTheta)));
    if angleError > 1e-8
        error('%s orientation must lie on a %.1f degree heading bin.', ...
            stateName,rad2deg(dTheta));
    end

    nodeId = double(lattice.nodeIdMap(ix,iy,headingBin+1));
    if nodeId == 0
        error('%s is unavailable: it is in collision, outside the robot-safe boundary, or not a valid node.',stateName);
    end
end
