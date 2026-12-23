function lattice = build_unicycle_lattice(primitives, cfg, env)
%BUILD_UNICYCLE_LATTICE Construct a collision-checked differential-drive lattice.
%
% lattice = build_unicycle_lattice(primitives, cfg, env)
%
% Inputs
%   primitives : struct array from generate_c2_unicycle_motion_primitives.m
%   cfg        : configuration saved in unicycle_motion_primitives.mat
%   env        : environment struct with fields:
%       xBounds       [xmin xmax] in metres
%       yBounds       [ymin ymax] in metres
%       obstacles     N-by-3 matrix [xCentre yCentre radius]
%       robotRadius   robot footprint radius in metres
%       safetyMargin  additional obstacle clearance in metres
%       rotationPenalty cost per 45-degree in-place rotation (metres-equivalent)
%       reversePenalty  additional cost for a reverse primitive (metres-equivalent)
%
% Output
%   lattice : nodes, lookup map, and collision-free directed adjacency lists.
%
% Notes
%   - A node is a discretized state (x,y,theta).
%   - Edges are the supplied motion primitives.
%   - Circular robot and circular obstacle footprints are used for collision checks.
%   - The primitive samples are checked at the time resolution stored in the library.

    requiredPrimitiveFields = {'startHeadingBin','endHeadingBin','gridOffset', ...
        'x','y','theta','action','vCommand','omegaCommand','duration'};
    for f = 1:numel(requiredPrimitiveFields)
        if ~isfield(primitives, requiredPrimitiveFields{f})
            error('Primitive library is missing field "%s".', requiredPrimitiveFields{f});
        end
    end

    requiredEnvFields = {'xBounds','yBounds','obstacles','robotRadius','safetyMargin'};
    for f = 1:numel(requiredEnvFields)
        if ~isfield(env, requiredEnvFields{f})
            error('Environment is missing field "%s".', requiredEnvFields{f});
        end
    end

    h = cfg.gridResolution;
    dTheta = cfg.headingResolution;
    nHeading = round(2*pi/dTheta);
    if abs(nHeading*dTheta - 2*pi) > 1e-8
        error('headingResolution must divide 2*pi exactly (within tolerance).');
    end

    if size(env.obstacles,2) ~= 3
        error('env.obstacles must be an N-by-3 matrix [xCentre yCentre radius].');
    end
    if any(env.obstacles(:,3) <= 0)
        error('Every obstacle radius must be positive.');
    end

    if ~isfield(env,'rotationPenalty') || isempty(env.rotationPenalty)
        env.rotationPenalty = 0.10;
    end
    if ~isfield(env,'reversePenalty') || isempty(env.reversePenalty)
        env.reversePenalty = 0.15;
    end

    % Keep the grid anchored to the map bounds. Boundary cells are removed
    % below if the robot footprint would extend outside the environment.
    xGrid = env.xBounds(1):h:env.xBounds(2);
    yGrid = env.yBounds(1):h:env.yBounds(2);
    nX = numel(xGrid);
    nY = numel(yGrid);

    % First create all collision-free configuration nodes.
    nodeIdMap = zeros(nX, nY, nHeading, 'uint32');
    maxNodes = nX*nY*nHeading;
    nodes = zeros(maxNodes,3);
    nodeGridIndices = zeros(maxNodes,3); % [ix iy headingBin], headingBin is zero-based
    nodeCount = 0;

    for iy = 1:nY
        y = yGrid(iy);
        for ix = 1:nX
            x = xGrid(ix);
            if ~isPositionFree(x, y, env)
                continue;
            end

            for k = 0:nHeading-1
                nodeCount = nodeCount + 1;
                nodeIdMap(ix,iy,k+1) = uint32(nodeCount);
                nodes(nodeCount,:) = [x, y, k*dTheta];
                nodeGridIndices(nodeCount,:) = [ix, iy, k];
            end
        end
    end

    nodes = nodes(1:nodeCount,:);
    nodeGridIndices = nodeGridIndices(1:nodeCount,:);
    if nodeCount == 0
        error('No free lattice nodes exist. Check the map and obstacle sizes.');
    end

    % Index primitives by their required starting heading.
    primitiveIndicesByHeading = cell(nHeading,1);
    for pIdx = 1:numel(primitives)
        k = mod(round(double(primitives(pIdx).startHeadingBin)), nHeading) + 1;
        primitiveIndicesByHeading{k}(end+1) = pIdx; %#ok<AGROW>
    end

    successors = cell(nodeCount,1);
    edgeCosts = cell(nodeCount,1);
    edgePrimitiveIndices = cell(nodeCount,1);
    edgeSource = zeros(0,1);
    edgeTarget = zeros(0,1);
    edgeCostVector = zeros(0,1);
    edgePrimitiveVector = zeros(0,1);

    % Expand each lattice node using only primitives that start at its heading.
    for nodeId = 1:nodeCount
        ix = nodeGridIndices(nodeId,1);
        iy = nodeGridIndices(nodeId,2);
        k = nodeGridIndices(nodeId,3);
        x0 = nodes(nodeId,1);
        y0 = nodes(nodeId,2);

        candidatePrimitiveIndices = primitiveIndicesByHeading{k+1};
        for j = 1:numel(candidatePrimitiveIndices)
            pIdx = candidatePrimitiveIndices(j);
            p = primitives(pIdx);

            offset = round(double(p.gridOffset(:).'));
            ix2 = ix + offset(1);
            iy2 = iy + offset(2);
            k2 = mod(round(double(p.endHeadingBin)), nHeading);

            if ix2 < 1 || ix2 > nX || iy2 < 1 || iy2 > nY
                continue;
            end

            targetId = double(nodeIdMap(ix2,iy2,k2+1));
            if targetId == 0
                continue;
            end

            if ~primitiveIsCollisionFree(p, x0, y0, env)
                continue;
            end

            % Cost = travelled distance + non-negative action penalties.
            px = double(p.x(:));
            py = double(p.y(:));
            travelledDistance = sum(hypot(diff(px), diff(py)));
            actionName = lower(char(p.action));
            edgeCost = travelledDistance;

            if contains(actionName, 'rotate')
                rotationAngle = abs(double(p.omegaCommand))*double(p.duration);
                edgeCost = edgeCost + env.rotationPenalty * ...
                    (rotationAngle / dTheta);
            elseif contains(actionName, 'reverse')
                edgeCost = edgeCost + env.reversePenalty;
            end

            successors{nodeId}(end+1) = targetId; %#ok<AGROW>
            edgeCosts{nodeId}(end+1) = edgeCost; %#ok<AGROW>
            edgePrimitiveIndices{nodeId}(end+1) = pIdx; %#ok<AGROW>

            edgeSource(end+1,1) = nodeId; %#ok<AGROW>
            edgeTarget(end+1,1) = targetId; %#ok<AGROW>
            edgeCostVector(end+1,1) = edgeCost; %#ok<AGROW>
            edgePrimitiveVector(end+1,1) = pIdx; %#ok<AGROW>
        end
    end

    lattice.nodes = nodes;
    lattice.nodeGridIndices = nodeGridIndices;
    lattice.nodeIdMap = nodeIdMap;
    lattice.xGrid = xGrid;
    lattice.yGrid = yGrid;
    lattice.gridResolution = h;
    lattice.headingResolution = dTheta;
    lattice.nHeading = nHeading;
    lattice.successors = successors;
    lattice.edgeCosts = edgeCosts;
    lattice.edgePrimitiveIndices = edgePrimitiveIndices;
    lattice.edges = struct('Source',edgeSource, 'Target',edgeTarget, ...
        'Cost',edgeCostVector, 'PrimitiveIndex',edgePrimitiveVector);
    lattice.primitives = primitives;
    lattice.cfg = cfg;
    lattice.env = env;
    lattice.numNodes = nodeCount;
    lattice.numEdges = numel(edgeSource);

    fprintf('Built state lattice: %d free nodes, %d collision-free directed edges.\n', ...
        lattice.numNodes, lattice.numEdges);
    fprintf('Map: x=[%.1f, %.1f] m, y=[%.1f, %.1f] m; grid=%.2f m; headings=%d.\n', ...
        env.xBounds(1), env.xBounds(2), env.yBounds(1), env.yBounds(2), h, nHeading);
end

function tf = isPositionFree(x, y, env)
% Check whether the circular robot footprint fits at one configuration.
    rRobot = env.robotRadius;
    if x < env.xBounds(1)+rRobot || x > env.xBounds(2)-rRobot || ...
       y < env.yBounds(1)+rRobot || y > env.yBounds(2)-rRobot
        tf = false;
        return;
    end

    tf = true;
    for oi = 1:size(env.obstacles,1)
        ox = env.obstacles(oi,1);
        oy = env.obstacles(oi,2);
        expandedRadius = env.obstacles(oi,3) + rRobot + env.safetyMargin;
        if (x-ox)^2 + (y-oy)^2 <= expandedRadius^2
            tf = false;
            return;
        end
    end
end

function tf = primitiveIsCollisionFree(p, x0, y0, env)
% Check every stored sample of a primitive against walls and inflated circles.
    worldX = x0 + double(p.x(:));
    worldY = y0 + double(p.y(:));
    rRobot = env.robotRadius;

    if any(worldX < env.xBounds(1)+rRobot) || ...
       any(worldX > env.xBounds(2)-rRobot) || ...
       any(worldY < env.yBounds(1)+rRobot) || ...
       any(worldY > env.yBounds(2)-rRobot)
        tf = false;
        return;
    end

    tf = true;
    for oi = 1:size(env.obstacles,1)
        ox = env.obstacles(oi,1);
        oy = env.obstacles(oi,2);
        expandedRadius = env.obstacles(oi,3) + rRobot + env.safetyMargin;
        if any((worldX-ox).^2 + (worldY-oy).^2 <= expandedRadius^2)
            tf = false;
            return;
        end
    end
end
