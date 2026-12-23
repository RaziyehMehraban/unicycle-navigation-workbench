function fig = unicycle_navigation_app()
%UNICYCLE_NAVIGATION_APP Interactive UI for differential-drive robot planning.
% Run from the extracted package folder:
%   unicycle_navigation_app
%
% Features:
%   - Draggable start and goal configurations on the left map.
%   - Add, drag, edit, and delete circular obstacles.
%   - Editable map, robot, speed, and acceleration limits.
%   - Sliders for outer/inner controller gains.
%   - Editable multi-objective A* weights.
%   - Two primary actions: plan the path, then run the simulation.
%     Motion-library generation is performed silently in the background.
%
% Requires MATLAB R2021a or newer (LaTeX UI-label Interpreter support).
% The application runs the complete planning and simulation workflow in MATLAB.

    rootDir = fileparts(mfilename('fullpath'));
    if isempty(rootDir), rootDir = pwd; end
    addpath(rootDir);

    %% Application state
    S = struct();
    S.rootDir = rootDir;
    S.outputDir = fullfile(rootDir,'output');
    if ~isfolder(S.outputDir), mkdir(S.outputDir); end
    S.baseMatPath = fullfile(rootDir,'data','unicycle_motion_primitives.mat');

    base = load(S.baseMatPath,'cfg');
    S.gridResolution = double(base.cfg.gridResolution);
    S.headingResolution = double(base.cfg.headingResolution);
    S.nHeading = round(2*pi/S.headingResolution);

    S.env = struct();
    S.env.xBounds = [-5 5];
    S.env.yBounds = [-4 4];
    S.env.obstacles = [ ...
        -2.5 -1.0 0.35; ...
        -1.0  1.5 0.45; ...
         0.5 -1.5 0.40; ...
         1.5  1.5 0.50; ...
         3.0 -0.5 0.35];
    S.env.robotRadius = 0.25;
    S.env.safetyMargin = 0.05;
    S.env.rotationPenalty = 0.10;
    S.env.reversePenalty = 0.15;
    S.env.startState = [-4 -3 0];
    S.env.goalState = [4 3 pi/2];

    S.params = struct( ...
        'vMax',2.0,'omegaMax',1.0, ...
        'aMax',0.5,'alphaMax',1.0,'aLatMax',0.5, ...
        'sampleTime',0.01,'settleTime',3.0, ...
        'kx',1.0,'ky',2.0,'kTheta',2.0, ...
        'KpV',4.0,'KpOmega',6.0, ...
        'targetUtilization',0.95,'maxRetimingIterations',10);

    S.weights = struct( ...
        'lengthWeight',1.0,'obstacleWeight',2.0, ...
        'clearanceTarget',0.40,'curvatureWeight',0.10, ...
        'curvatureReference',1.0,'smoothnessWeight',0.18, ...
        'curvatureJumpReference',1.0, ...
        'penalizeInitialCurvature',true, ...
        'penalizeTerminalCurvature',true);

    S.primitives = [];
    S.cfg = [];
    S.lattice = [];
    S.pathResult = [];
    S.selected = [];
    S.trajectory = [];
    S.tracking = [];
    S.retimingReport = [];
    S.addObstacleMode = false;
    S.dragTarget = '';
    S.dragIndex = 0;
    S.selectedObstacle = 1;
    S.obstacleHandles = {};
    S.startMarker = [];
    S.goalMarker = [];
    S.startArrow = [];
    S.goalArrow = [];
    S.pathLine = [];
    S.referenceLine = [];
    S.actualLine = [];

    H = struct();

    %% Main window and two-column layout
    screen = get(groot,'ScreenSize');
    winW = min(1580,max(1280,screen(3)-80));
    winH = min(980,max(880,screen(4)-120));
    fig = uifigure('Name','Differential-Drive Robot Navigation Workbench', ...
        'Position',[0 0 winW winH], ...
        'Color',[0.96 0.97 0.98]);

    leftW = round(winW*0.55);
    rightX = leftW+18;
    rightW = winW-rightX-18;

    mapPanel = uipanel(fig,'Title','Geometric environment and planned path', ...
        'Position',[10 10 leftW-15 winH-20], ...
        'BackgroundColor',[1 1 1], 'FontWeight','bold');
    H.Axes = uiaxes(mapPanel,'Position',[0 0 leftW-85 winH-130]);
    H.Axes.Box = 'on';
    H.Axes.XGrid = 'on'; H.Axes.YGrid = 'on';
    H.Axes.GridAlpha = 0.18;
    H.Axes.NextPlot = 'add';
    H.Axes.ButtonDownFcn = @onAxesClick;
    H.Axes.HitTest = 'on';
    H.Axes.PickableParts = 'all';
    H.Axes.TickLabelInterpreter = 'latex';
    xlabel(H.Axes,'$x$ (m)','Interpreter','latex');
    ylabel(H.Axes,'$y$ (m)','Interpreter','latex');
    title(H.Axes,'Drag start / goal / obstacles; use Add obstacle to place new obstacles', ...
        'Interpreter','latex');

    H.MapHint = makeLatexLabel(mapPanel,'Position',[30 12 leftW-90 22], ...
        'Text','Green = start | Orange = goal | Red = obstacles | Dashed rings = inflated safety boundaries', ...
        'FontColor',[0.25 0.30 0.35]);

    H.Tabs = uitabgroup(fig,'Position',[rightX 10 rightW winH-20]);
    H.TabScenario = uitab(H.Tabs,'Title','Scenario');
    H.TabLimits = uitab(H.Tabs,'Title','Limits');
    H.TabGains = uitab(H.Tabs,'Title','Controller');
    H.TabPlanner = uitab(H.Tabs,'Title','Planner');
    H.TabPipeline = uitab(H.Tabs,'Title','Pipeline');

    buildScenarioTab();
    buildLimitsTab();
    buildGainsTab();
    buildPlannerTab();
    buildPipelineTab();

    fig.WindowButtonMotionFcn = @onMouseMove;
    fig.WindowButtonUpFcn = @onMouseUp;
    fig.CloseRequestFcn = @onClose;

    refreshMap();
    setStatus('Ready. Move the start/goal markers, edit obstacles and run the pipeline.');
    addLog('Workbench initialized. Base motion library is bundled with this package.');

    %% --------------------------- UI BUILDERS ---------------------------
    function buildScenarioTab()
        makeLatexLabel(H.TabScenario,'Position',[18 775 520 25], ...
            'Text','Start and goal configurations','FontWeight','bold','FontSize',14);
        H.startX = makeField(H.TabScenario,'Start $x$ (m)',18,728,-4,[-30 30],@onPoseChanged,90);
        H.startY = makeField(H.TabScenario,'Start $y$ (m)',205,728,-3,[-30 30],@onPoseChanged,90);
        H.startTheta = makeField(H.TabScenario,'Start heading $\theta$ (deg)',392,728,0,[-360 360],@onPoseChanged,120);
        H.goalX = makeField(H.TabScenario,'Goal $x$ (m)',18,650,4,[-30 30],@onPoseChanged,90);
        H.goalY = makeField(H.TabScenario,'Goal $y$ (m)',205,650,3,[-30 30],@onPoseChanged,90);
        H.goalTheta = makeField(H.TabScenario,'Goal heading $\theta$ (deg)',392,650,90,[-360 360],@onPoseChanged,120);
        makeLatexLabel(H.TabScenario,'Position',[18 610 530 24], ...
            'Text','Positions snap to the lattice grid; headings snap to the heading bins.', ...
            'FontColor',[0.35 0.38 0.42]);

        H.AddObstacleButton = makeButton(H.TabScenario,'push', ...
            'Position',[18 565 160 32],'Text','Add obstacle: click map', ...
            'ButtonPushedFcn',@onAddObstacleMode);
        H.DeleteObstacleButton = makeButton(H.TabScenario,'push', ...
            'Position',[190 565 145 32],'Text','Delete selected', ...
            'ButtonPushedFcn',@onDeleteObstacle);
        H.ResetButton = makeButton(H.TabScenario,'push', ...
            'Position',[347 565 145 32],'Text','Reset scenario', ...
            'ButtonPushedFcn',@onResetScenario);

        makeLatexLabel(H.TabScenario,'Position',[18 525 350 22], ...
            'Text','Obstacles [x, y, radius] (edit table cells)', ...
            'FontWeight','bold');
        H.ObstacleTable = uitable(H.TabScenario,'Position',[18 175 520 345], ...
            'Data',S.env.obstacles,'ColumnName',{'x (m)','y (m)','radius (m)'}, ...
            'ColumnEditable',[true true true], ...
            'ColumnWidth',{145,145,145}, ...
            'CellEditCallback',@onObstacleTableEdit, ...
            'CellSelectionCallback',@onObstacleTableSelect);

        makeLatexLabel(H.TabScenario,'Position',[18 130 175 22], ...
            'Text','Selected obstacle radius','FontWeight','bold');
        H.ObstacleRadiusSlider = uislider(H.TabScenario,'Position',[20 105 330 3], ...
            'Limits',[0.05 3.00],'Value',0.35, ...
            'ValueChangingFcn',@onObstacleRadiusChanging, ...
            'ValueChangedFcn',@onObstacleRadiusChanged);
        H.ObstacleRadiusEdit = uieditfield(H.TabScenario,'numeric', ...
            'Position',[380 92 100 28],'Limits',[0.05 3.00],'Value',0.35, ...
            'ValueChangedFcn',@onObstacleRadiusEdit);
        H.SelectedObstacleLabel = makeLatexLabel(H.TabScenario,'Position',[18 62 500 22], ...
            'Text','Selected: O1','FontColor',[0.25 0.30 0.35]);
    end

    function buildLimitsTab()
        makeLatexLabel(H.TabLimits,'Position',[18 775 520 25], ...
            'Text','Environment and robot constraints','FontWeight','bold','FontSize',14);
        H.xMin = makeField(H.TabLimits,'Map $x_{\min}$',18,720,-5,[-30 0],@onLimitsChanged,240);
        H.xMax = makeField(H.TabLimits,'Map $x_{\max}$',285,720,5,[0 30],@onLimitsChanged,240);
        H.yMin = makeField(H.TabLimits,'Map $y_{\min}$',18,650,-4,[-30 0],@onLimitsChanged,240);
        H.yMax = makeField(H.TabLimits,'Map $y_{\max}$',285,650,4,[0 30],@onLimitsChanged,240);
        H.robotRadius = makeField(H.TabLimits,'Robot radius $r_{\mathrm{robot}}$ (m)',18,580,0.25,[0.05 2],@onLimitsChanged,240);
        H.safetyMargin = makeField(H.TabLimits,'Safety margin $d_{\mathrm{safe}}$ (m)',285,580,0.05,[0 2],@onLimitsChanged,240);
        H.vMax = makeField(H.TabLimits,'Maximum linear speed $v_{\max}$ (m/s)',18,510,2,[0.05 5],@onLimitsChanged,240);
        H.omegaMax = makeField(H.TabLimits,'Maximum angular speed $\omega_{\max}$ (rad/s)',285,510,1,[0.05 5],@onLimitsChanged,240);
        H.aMax = makeField(H.TabLimits,'Linear acceleration limit $a_{\max}$ ($\mathrm{m/s^2}$)',18,440,0.5,[0.01 5],@onLimitsChanged,240);
        H.alphaMax = makeField(H.TabLimits,'Angular acceleration limit $\alpha_{\max}$ ($\mathrm{rad/s^2}$)',285,440,1,[0.01 10],@onLimitsChanged,240);
        H.aLatMax = makeField(H.TabLimits,'Lateral acceleration limit $a_{\mathrm{lat,max}}$ ($\mathrm{m/s^2}$)',18,370,0.5,[0.01 5],@onLimitsChanged,240);
        H.sampleTime = makeField(H.TabLimits,'Sample time $T_s$ (s)',285,370,0.01,[0.001 0.01],@onLimitsChanged,240);
        H.settleTime = makeField(H.TabLimits,'Goal settling time (s)',18,300,3,[0 30],@onLimitsChanged,240);
        H.targetUtilization = makeField(H.TabLimits,'Retiming target utilization',285,300,0.95,[0.60 0.99],@onLimitsChanged,240);

        makeLatexLabel(H.TabLimits,'Position',[18 230 520 24], ...
            'Text',sprintf('Lattice resolution: %.3f m (fixed by bundled primitive library)',S.gridResolution), ...
            'FontWeight','bold');
        makeLatexLabel(H.TabLimits,'Position',[18 198 520 24], ...
            'Text',sprintf('Heading resolution: %.1f deg (fixed by bundled primitive library)',rad2deg(S.headingResolution)), ...
            'FontWeight','bold');
    end

    function buildGainsTab()
        makeLatexLabel(H.TabGains,'Position',[18 775 520 25], ...
            'Text','Controller gains (drag sliders or edit values)', ...
            'FontWeight','bold','FontSize',14);
        H.Gains = struct();
        H.Gains.kx = makeSlider(H.TabGains,'Outer gain $k_x$',18,710,0,5,S.params.kx,0.01);
        H.Gains.ky = makeSlider(H.TabGains,'Outer gain $k_y$',18,595,0,8,S.params.ky,0.01);
        H.Gains.kTheta = makeSlider(H.TabGains,'Outer gain $k_{\theta}$',18,480,0,8,S.params.kTheta,0.01);
        H.Gains.KpV = makeSlider(H.TabGains,'Inner $P$ gain $K_{p,v}$',18,365,0.5,10,S.params.KpV,0.01);
        H.Gains.KpOmega = makeSlider(H.TabGains,'Inner $P$ gain $K_{p,\omega}$',18,250,0.5,10,S.params.KpOmega,0.01);
        makeLatexLabel(H.TabGains,'Position',[18 160 520 70], ...
            'Text',['Outer loop: trajectory tracking. Inner loop: proportional velocity controller. The inner loop applies proportional velocity control followed by torque mixing and first-order velocity dynamics.'], ...
            'WordWrap','on','FontColor',[0.30 0.34 0.38]);
    end

    function buildPlannerTab()
        makeLatexLabel(H.TabPlanner,'Position',[18 775 520 25], ...
            'Text','Multi-objective A* cost weights', ...
            'FontWeight','bold','FontSize',14);
        H.lengthWeight = makeField(H.TabPlanner,'Length weight',18,710,1,[0.01 20],@onPlannerChanged,240);
        H.obstacleWeight = makeField(H.TabPlanner,'Obstacle weight',285,710,2,[0 50],@onPlannerChanged,240);
        H.clearanceTarget = makeField(H.TabPlanner,'Preferred extra clearance (m)',18,640,0.4,[0.05 3],@onPlannerChanged,240);
        H.curvatureWeight = makeField(H.TabPlanner,'Curvature weight',285,640,0.1,[0 10],@onPlannerChanged,240);
        H.curvatureReference = makeField(H.TabPlanner,'Curvature reference (1/m)',18,570,1,[0.05 10],@onPlannerChanged,240);
        H.smoothnessWeight = makeField(H.TabPlanner,'Smoothness weight',285,570,0.18,[0 10],@onPlannerChanged,240);
        H.curvatureJumpReference = makeField(H.TabPlanner,'Curvature-jump reference',18,500,1,[0.05 10],@onPlannerChanged,240);
        H.rotationPenalty = makeField(H.TabPlanner,'Rotation penalty',285,500,0.10,[0 10],@onPlannerChanged,240);
        H.reversePenalty = makeField(H.TabPlanner,'Reverse penalty',18,430,0.15,[0 10],@onPlannerChanged,240);
        H.PenalizeInitial = uicheckbox(H.TabPlanner,'Position',[285 430 22 25], ...
            'Text','','Value',true,'ValueChangedFcn',@onPlannerChanged);
        makeLatexLabel(H.TabPlanner,'Position',[312 430 220 25], ...
            'Text','Penalize initial curvature');
        H.PenalizeTerminal = uicheckbox(H.TabPlanner,'Position',[18 370 22 25], ...
            'Text','','Value',true,'ValueChangedFcn',@onPlannerChanged);
        makeLatexLabel(H.TabPlanner,'Position',[45 370 220 25], ...
            'Text','Penalize terminal curvature');
        makeLatexLabel(H.TabPlanner,'Position',[18 270 520 90], ...
            'Text',['Changing planner weights affects the next path search. The length weight must remain positive so the Euclidean A* heuristic stays admissible.'], ...
            'WordWrap','on','FontColor',[0.30 0.34 0.38]);
    end

    function buildPipelineTab()
        makeLatexLabel(H.TabPipeline,'Position',[18 775 520 25], ...
            'Text','Run the navigation pipeline', ...
            'FontWeight','bold','FontSize',14);

        H.PlanButton = makeButton(H.TabPipeline,'push', ...
            'Position',[18 710 510 48], ...
            'Text','1. Plan path (generate library + State Lattice + A*)', ...
            'FontWeight','bold','ButtonPushedFcn',@onFindPath);

        H.RunSimulationButton = makeButton(H.TabPipeline,'push', ...
            'Position',[18 645 510 48], ...
            'Text','2. Run simulation (time parameterization + controller)', ...
            'FontWeight','bold','ButtonPushedFcn',@onRunSimulation);
        H.RunSimulationButton.Enable = 'off';

        H.PlotButton = makeButton(H.TabPipeline,'push', ...
            'Position',[18 585 245 34],'Text','Show tracking figures', ...
            'ButtonPushedFcn',@onShowResults);
        H.ExportButton = makeButton(H.TabPipeline,'push', ...
            'Position',[280 585 248 34],'Text','Export scenario and results', ...
            'ButtonPushedFcn',@onExportResults);

        H.Status = makeLatexLabel(H.TabPipeline,'Position',[18 540 520 25], ...
            'Text','Ready','FontWeight','bold','FontColor',[0.1 0.35 0.1]);
        makeLatexLabel(H.TabPipeline,'Position',[18 505 520 22], ...
            'Text','Activity log','FontWeight','bold');
        H.Log = uitextarea(H.TabPipeline,'Position',[18 20 510 475], ...
            'Editable','off','Value',{'Workbench ready.'});
        makeLatexLabel(H.TabPipeline,'Position',[18 5 520 15], ...
            'Text','Outputs are saved in the package output/ folder.','FontSize',10, ...
            'FontColor',[0.4 0.4 0.4]);
    end

    function h = makeLatexLabel(varargin)
        h = uilabel(varargin{:});
        h.Interpreter = 'latex';
    end

    function h = makeButton(parent,varargin)
        h = uibutton(parent,varargin{:});
        if isprop(h,'Interpreter')
            h.Interpreter = 'latex';
        end
    end

    function h = makeField(parent,label,x,y,value,limits,callback,labelWidth)
        if nargin < 8, labelWidth=130; end
        makeLatexLabel(parent,'Position',[x y+27 labelWidth 18], ...
            'Text',label,'FontSize',11);
        h = uieditfield(parent,'numeric','Position',[x y 145 25], ...
            'Value',value,'Limits',limits,'ValueChangedFcn',callback);
    end

    function g = makeSlider(parent,label,x,y,lo,hi,value,step)
        g.titleLabel = makeLatexLabel(parent,'Position',[x y+35 360 22], ...
            'Text',sprintf('%s  (%.3f)',label,value),'FontWeight','bold');
        g.slider = uislider(parent,'Position',[x y+15 390 3], ...
            'Limits',[lo hi],'Value',value, ...
            'ValueChangingFcn',@(src,event)onGainSlider(labelKey(label),event.Value), ...
            'ValueChangedFcn',@(src,event)onGainSlider(labelKey(label),src.Value));
        g.edit = uieditfield(parent,'numeric','Position',[420 y+3 90 26], ...
            'Limits',[lo hi],'Value',value, ...
            'ValueChangedFcn',@(src,event)onGainEdit(labelKey(label),src.Value));
        g.titleText = label;
    end

    function key = labelKey(label)
        switch label
            case 'Outer gain $k_x$', key='kx';
            case 'Outer gain $k_y$', key='ky';
            case 'Outer gain $k_{\theta}$', key='kTheta';
            case 'Inner $P$ gain $K_{p,v}$', key='KpV';
            otherwise, key='KpOmega';
        end
    end

    %% ---------------------------- UI CALLBACKS -------------------------
    function onPoseChanged(~,~)
        try
            syncScenarioFromUI();
            clearComputed();
            refreshMap();
            addLog('Start/goal updated and snapped to the lattice. Previous results cleared.');
        catch ME
            showError(ME);
        end
    end

    function onLimitsChanged(~,~)
        try
            syncLimitsFromUI();
            clearComputed();
            refreshMap();
            addLog('Environment or robot constraints changed. Re-run planning and simulation.');
        catch ME
            showError(ME);
        end
    end

    function onPlannerChanged(~,~)
        syncWeightsFromUI();
        clearComputed();
        addLog('Planner weights updated. Re-run path search to apply them.');
    end

    function onGainSlider(key,value)
        S.params.(key) = value;
        H.Gains.(key).edit.Value = value;
        H.Gains.(key).titleLabel.Text = sprintf('%s  (%.3f)',H.Gains.(key).titleText,value);
        S.tracking = [];
        deleteIfGraphics(S.actualLine); S.actualLine=[];
        setStatus(sprintf('Controller gain %s = %.3f. Re-run tracking to update the actual trajectory.',key,value));
    end

    function onGainEdit(key,value)
        H.Gains.(key).slider.Value = value;
        onGainSlider(key,value);
    end

    function onObstacleTableEdit(~,event)
        try
            data = H.ObstacleTable.Data;
            if isempty(data), data=zeros(0,3); end
            if size(data,2) ~= 3 || any(~isfinite(data(:))) || any(data(:,3)<0.05) || any(data(:,3)>3.0)
                error('Obstacle table requires finite [x,y,radius] values with radii between 0.05 and 3.0 m.');
            end
            S.env.obstacles = double(data);
            if isempty(S.env.obstacles)
                S.selectedObstacle=0;
            else
                S.selectedObstacle=min(max(event.Indices(1),1),size(S.env.obstacles,1));
            end
            updateSelectedObstacleControls();
            clearComputed(); refreshMap();
            addLog('Obstacle table edited. Previous computed path cleared.');
        catch ME
            H.ObstacleTable.Data=S.env.obstacles;
            showError(ME);
        end
    end

    function onObstacleTableSelect(~,event)
        if isempty(event.Indices), return; end
        row=event.Indices(1);
        if row>=1 && row<=size(S.env.obstacles,1)
            S.selectedObstacle=row;
            updateSelectedObstacleControls();
            refreshObstacleStyles();
        end
    end

    function onObstacleRadiusChanging(~,event)
        updateObstacleRadius(event.Value,false);
    end

    function onObstacleRadiusChanged(src,~)
        updateObstacleRadius(src.Value,true);
    end

    function onObstacleRadiusEdit(src,~)
        updateObstacleRadius(src.Value,true);
        H.ObstacleRadiusSlider.Value=src.Value;
    end

    function updateObstacleRadius(value,clearResults)
        if S.selectedObstacle<1 || S.selectedObstacle>size(S.env.obstacles,1), return; end
        value=min(max(value,0.05),3.00);
        S.env.obstacles(S.selectedObstacle,3)=value;
        H.ObstacleRadiusSlider.Value=value;
        H.ObstacleRadiusEdit.Value=value;
        H.ObstacleTable.Data=S.env.obstacles;
        H.SelectedObstacleLabel.Text=sprintf('Selected: O%d | radius %.3f m',S.selectedObstacle,value);
        if isgraphics(S.obstacleHandles{S.selectedObstacle})
            [xx,yy]=circleXY(S.env.obstacles(S.selectedObstacle,1:2),value);
            set(S.obstacleHandles{S.selectedObstacle},'XData',xx,'YData',yy);
        end
        if clearResults
            clearComputed(); refreshMap();
        end
    end

    function onAddObstacleMode(~,~)
        S.addObstacleMode = ~S.addObstacleMode;
        if S.addObstacleMode
            H.AddObstacleButton.Text='Click map to place obstacle...';
            setStatus('Add-obstacle mode: click an empty location on the map.');
        else
            H.AddObstacleButton.Text='Add obstacle: click map';
            setStatus('Add-obstacle mode cancelled.');
        end
    end

    function onAxesClick(~,~)
        if ~S.addObstacleMode, return; end
        cp=H.Axes.CurrentPoint;
        x=cp(1,1); y=cp(1,2);
        if x<S.env.xBounds(1) || x>S.env.xBounds(2) || y<S.env.yBounds(1) || y>S.env.yBounds(2)
            return;
        end
        S.env.obstacles(end+1,:)=[x y 0.35];
        S.selectedObstacle=size(S.env.obstacles,1);
        S.addObstacleMode=false;
        H.AddObstacleButton.Text='Add obstacle: click map';
        H.ObstacleTable.Data=S.env.obstacles;
        updateSelectedObstacleControls();
        clearComputed(); refreshMap();
        addLog(sprintf('Added obstacle O%d at (%.2f, %.2f), radius 0.35 m.', ...
            S.selectedObstacle,x,y));
    end

    function onDeleteObstacle(~,~)
        if S.selectedObstacle<1 || S.selectedObstacle>size(S.env.obstacles,1)
            setStatus('Select an obstacle before deleting.'); return;
        end
        old=S.selectedObstacle;
        S.env.obstacles(old,:)=[];
        if isempty(S.env.obstacles), S.selectedObstacle=0;
        else, S.selectedObstacle=min(old,size(S.env.obstacles,1)); end
        H.ObstacleTable.Data=S.env.obstacles;
        updateSelectedObstacleControls();
        clearComputed(); refreshMap();
        addLog(sprintf('Deleted obstacle O%d.',old));
    end

    function onResetScenario(~,~)
        S.env.xBounds=[-5 5]; S.env.yBounds=[-4 4];
        S.env.obstacles=[-2.5 -1 0.35;-1 1.5 0.45;0.5 -1.5 0.4;1.5 1.5 0.5;3 -0.5 0.35];
        S.env.robotRadius=0.25; S.env.safetyMargin=0.05;
        S.env.startState=[-4 -3 0]; S.env.goalState=[4 3 pi/2];
        H.startX.Value=-4; H.startY.Value=-3; H.startTheta.Value=0;
        H.goalX.Value=4; H.goalY.Value=3; H.goalTheta.Value=90;
        H.xMin.Value=-5; H.xMax.Value=5; H.yMin.Value=-4; H.yMax.Value=4;
        H.robotRadius.Value=0.25; H.safetyMargin.Value=0.05;
        H.ObstacleTable.Data=S.env.obstacles;
        H.rotationPenalty.Value=0.10; H.reversePenalty.Value=0.15;
        S.selectedObstacle=1; updateSelectedObstacleControls();
        clearComputed(); refreshMap();
        addLog('Default scenario restored.');
    end

    function onFindPath(~,~)
        try
            syncAllFromUI();
            validateMapBounds();
            clearComputed();
            libraryWasMissing = isempty(S.primitives);
            if libraryWasMissing
                setStatus('Generating the C2 motion library in the background...');
            else
                setStatus('Building collision-checked State Lattice...');
            end
            drawnow;
            ensureLibrary(false);
            if libraryWasMissing
                addLog(sprintf('Generated %d C2 motion primitives silently (library figure suppressed).', ...
                    numel(S.primitives)));
            end
            setStatus('Building collision-checked State Lattice...'); drawnow;
            S.lattice=build_unicycle_lattice(S.primitives,S.cfg,S.env);
            setStatus('Running multi-objective A* search...'); drawnow;
            S.pathResult=lattice_astar_multiobjective(S.lattice, ...
                S.env.startState,S.env.goalState,S.weights);
            if ~S.pathResult.success
                error('A* did not find a path: %s',S.pathResult.reason);
            end
            S.selected=S.lattice.primitives(S.pathResult.primitiveIndices);
            S.trajectory=[]; S.tracking=[]; S.retimingReport=[];
            H.RunSimulationButton.Enable='on';
            refreshMap();
            setStatus(sprintf('Path found: %.3f m, %d transitions, clearance %.3f m.', ...
                S.pathResult.totalLength,numel(S.selected),S.pathResult.minimumClearance));
            addLog(sprintf('A* path found. Length %.4f m; cost %.4f; clearance %.4f m; %d transitions.', ...
                S.pathResult.totalLength,S.pathResult.totalCost,S.pathResult.minimumClearance,numel(S.selected)));
        catch ME
            showError(ME);
        end
    end

    function onTimeParameterize(~,~)
        try
            if isempty(S.pathResult) || ~S.pathResult.success
                onFindPath([],[]);
                if isempty(S.pathResult) || ~S.pathResult.success, return; end
            end
            syncLimitsFromUI();
            % The path time-parameterizer supports forward/reverse translation
            % and in-place rotation. Translation phases are grouped by travel
            % direction; rotations are time-parameterized as angular phases.
            opts=struct('maxLinearSpeed',S.params.vMax, ...
                'maxAngularSpeed',S.params.omegaMax, ...
                'maxTangentialAcceleration',S.params.aMax, ...
                'maxAngularAcceleration',S.params.alphaMax, ...
                'maxLateralAcceleration',S.params.aLatMax, ...
                'sampleTime',S.params.sampleTime, ...
                'respectPrimitiveSpeedCaps',true);
            setStatus('Time-parameterizing the selected path...'); drawnow;
            S.trajectory=time_parameterize_unicycle_path( ...
                S.selected,S.pathResult.pathStates,opts);
            S.tracking=[]; S.retimingReport=[];
            refreshMap();
            addLog(sprintf(['Time parameterization complete: %.3f s, %.3f m, ' ...
                '%d in-place rotations.'],S.trajectory.totalTime, ...
                S.trajectory.pathLength,S.trajectory.diagnostics.rotationPrimitiveCount));
            setStatus(sprintf('Time parameterized: %.2f s at %.3f m/s maximum reference speed.', ...
                S.trajectory.totalTime,max(abs(S.trajectory.v))));
        catch ME
            showError(ME);
        end
    end

    function onAutoRetime(~,~)
        try
            if isempty(S.trajectory)
                onTimeParameterize([],[]);
                if isempty(S.trajectory), return; end
            end
            syncAllFromUI();
            baseTraj=S.trajectory;
            scale=1.0; passed=false; history=zeros(S.params.maxRetimingIterations,7);
            p=S.params;
            for it=1:S.params.maxRetimingIterations
                trial=applyGlobalTimeScale(baseTraj,scale);
                track=unicycle_app_simulate_tracking(trial,p,S.env);
                m=track.metrics;
                tLin=p.targetUtilization*p.aMax; tAng=p.targetUtilization*p.alphaMax; tLat=p.targetUtilization*p.aLatMax;
                passed=m.maxAbsLinearAcceleration<=tLin+1e-6 && ...
                    m.maxAbsAngularAcceleration<=tAng+1e-6 && ...
                    m.maxAbsLateralAcceleration<=tLat+1e-6 && ...
                    m.maxAbsLinearSpeed<=p.vMax+1e-8 && ...
                    m.maxAbsAngularSpeed<=p.omegaMax+1e-8 && ...
                    m.minimumClearance>0;
                history(it,:)=[it scale trial.t(end) m.maxAbsLinearAcceleration ...
                    m.maxAbsAngularAcceleration m.maxAbsLateralAcceleration double(passed)];
                addLog(sprintf('Retiming %d: scale %.4f | a %.4f | alpha %.4f | lateral %.4f | %s', ...
                    it,scale,m.maxAbsLinearAcceleration,m.maxAbsAngularAcceleration, ...
                    m.maxAbsLateralAcceleration,yesNo(passed)));
                if passed, break; end
                ratios=[m.maxAbsLinearAcceleration/max(tLin,eps), ...
                    m.maxAbsAngularAcceleration/max(tAng,eps), ...
                    m.maxAbsLateralAcceleration/max(tLat,eps)];
                scale=scale*max(1.02,1.02*sqrt(max(ratios)));
                if scale>8, break; end
            end
            history=history(1:it,:);
            scale=trial.globalTimeScale;
            S.trajectory=trial;
            S.tracking=track;
            S.retimingReport=struct('passed',passed,'scale',scale,'history',history);
            refreshMap();
            if passed
                setStatus(sprintf('Auto-retiming passed at scale %.4f; duration %.2f s.',scale,S.trajectory.t(end)));
            else
                setStatus('Auto-retiming did not satisfy every target. Inspect the metrics and tune the controller.');
                uialert(fig,'The final retiming iteration did not satisfy every acceleration/clearance target. Results are retained for diagnosis.','Retiming not fully passed');
            end
        catch ME
            showError(ME);
        end
    end

    function onRunSimulation(~,~)
        try
            if isempty(S.pathResult) || ~S.pathResult.success || isempty(S.selected)
                uialert(fig,'Plan a path first. The motion library will be generated automatically during path planning.','Path not planned');
                return;
            end

            syncAllFromUI();
            S.trajectory=[];
            S.tracking=[];
            S.retimingReport=[];

            setStatus('Time-parameterizing the planned path...'); drawnow;
            onTimeParameterize([],[]);
            if isempty(S.trajectory)
                return;
            end

            setStatus('Applying controller-aware retiming and running the two-layer simulation...'); drawnow;
            onAutoRetime([],[]);
            if isempty(S.tracking)
                return;
            end

            m=S.tracking.metrics;
            addLog(sprintf(['Navigation simulation complete: position RMSE %.4f m; ' ...
                'heading RMSE %.3f deg; final error %.4f m; clearance %.4f m.'], ...
                m.positionRMSE,rad2deg(m.headingRMSE), ...
                m.finalPositionError,m.minimumClearance));
            if ~isempty(S.retimingReport) && S.retimingReport.passed
                setStatus(sprintf('Simulation complete. Position RMSE %.2f cm; retiming passed.', ...
                    100*m.positionRMSE));
            else
                setStatus(sprintf('Simulation complete. Position RMSE %.2f cm; inspect retiming status.', ...
                    100*m.positionRMSE));
            end
        catch ME
            showError(ME);
        end
    end

    function onShowResults(~,~)
        if isempty(S.tracking)
            uialert(fig,'Run a simulation before opening the tracking plots.','No tracking results');
            return;
        end
        unicycle_app_plot_results(S.tracking,S.env,S.params);
    end

    function onExportResults(~,~)
        try
            syncAllFromUI();
            scenario=S.env; parameters=S.params; plannerWeights=S.weights;
            primitives=S.primitives; lattice=S.lattice; pathResult=S.pathResult;
            selectedPrimitives=S.selected; trajectory=S.trajectory;
            tracking=S.tracking; retimingReport=S.retimingReport;
            outFile=fullfile(S.outputDir,'unicycle_navigation_app_results.mat');
            save(outFile,'scenario','parameters','plannerWeights','primitives', ...
                'lattice','pathResult','selectedPrimitives','trajectory', ...
                'tracking','retimingReport','-v7.3');
            pngFile=fullfile(S.outputDir,'unicycle_navigation_app_map.png');
            try
                exportgraphics(H.Axes,pngFile,'Resolution',180);
            catch
                saveas(H.Axes,pngFile);
            end
            addLog(['Exported results to ' outFile]);
            setStatus('Scenario and available results exported.');
        catch ME
            showError(ME);
        end
    end

    %% --------------------------- MOUSE HANDLING ------------------------
    function onStartMouseDown(~,~)
        S.dragTarget='start'; S.dragIndex=0; clearComputed();
        setStatus('Dragging start configuration. Release mouse to finish.');
    end

    function onGoalMouseDown(~,~)
        S.dragTarget='goal'; S.dragIndex=0; clearComputed();
        setStatus('Dragging goal configuration. Release mouse to finish.');
    end

    function onObstacleMouseDown(idx,src,event)
        %#ok<INUSD> src/event are supplied by the graphics callback.
        if idx<1 || idx>size(S.env.obstacles,1), return; end
        S.selectedObstacle=idx;
        S.dragTarget='obstacle'; S.dragIndex=idx;
        updateSelectedObstacleControls();
        refreshObstacleStyles();
        clearComputed();
        setStatus(sprintf('Dragging obstacle O%d. Release mouse to finish.',idx));
    end

    function onMouseMove(~,~)
        if isempty(S.dragTarget), return; end
        cp=H.Axes.CurrentPoint;
        mx=cp(1,1); my=cp(1,2);
        mx=min(max(mx,S.env.xBounds(1)),S.env.xBounds(2));
        my=min(max(my,S.env.yBounds(1)),S.env.yBounds(2));
        switch S.dragTarget
            case 'start'
                x=snapToGrid(mx,S.env.xBounds(1),S.env.xBounds(2)); y=snapToGrid(my,S.env.yBounds(1),S.env.yBounds(2));
                S.env.startState(1:2)=[x y];
                H.startX.Value=x; H.startY.Value=y;
                if isgraphics(S.startMarker), set(S.startMarker,'XData',x,'YData',y); end
                updatePoseArrows();
            case 'goal'
                x=snapToGrid(mx,S.env.xBounds(1),S.env.xBounds(2)); y=snapToGrid(my,S.env.yBounds(1),S.env.yBounds(2));
                S.env.goalState(1:2)=[x y];
                H.goalX.Value=x; H.goalY.Value=y;
                if isgraphics(S.goalMarker), set(S.goalMarker,'XData',x,'YData',y); end
                updatePoseArrows();
            case 'obstacle'
                idx=S.dragIndex;
                if idx>=1 && idx<=size(S.env.obstacles,1)
                    S.env.obstacles(idx,1:2)=[mx my];
                    if numel(S.obstacleHandles)>=idx && isgraphics(S.obstacleHandles{idx})
                        [xx,yy]=circleXY([mx my],S.env.obstacles(idx,3));
                        set(S.obstacleHandles{idx},'XData',xx,'YData',yy);
                    end
                    H.ObstacleTable.Data=S.env.obstacles;
                end
        end
        drawnow limitrate;
    end

    function onMouseUp(~,~)
        if ~isempty(S.dragTarget)
            what=S.dragTarget; S.dragTarget=''; S.dragIndex=0;
            refreshMap();
            addLog(['Finished dragging ' what '.']);
            setStatus('Map updated. Re-run path planning.');
        end
    end

    %% --------------------------- STATE HELPERS -------------------------
    function syncScenarioFromUI()
        syncLimitsFromUI();
        x0=snapToGrid(H.startX.Value,S.env.xBounds(1),S.env.xBounds(2));
        y0=snapToGrid(H.startY.Value,S.env.yBounds(1),S.env.yBounds(2));
        xg=snapToGrid(H.goalX.Value,S.env.xBounds(1),S.env.xBounds(2));
        yg=snapToGrid(H.goalY.Value,S.env.yBounds(1),S.env.yBounds(2));
        th0=snapHeading(deg2rad(H.startTheta.Value));
        thg=snapHeading(deg2rad(H.goalTheta.Value));
        S.env.startState=[x0 y0 th0];
        S.env.goalState=[xg yg thg];
        H.startX.Value=x0; H.startY.Value=y0; H.goalX.Value=xg; H.goalY.Value=yg;
        H.startTheta.Value=rad2deg(th0); H.goalTheta.Value=rad2deg(thg);
        data=H.ObstacleTable.Data;
        if isempty(data), data=zeros(0,3); end
        if size(data,2)~=3 || any(~isfinite(data(:))) || any(data(:,3)<0.05) || any(data(:,3)>3.0)
            error('Obstacle table radii must be between 0.05 and 3.0 m.');
        end
        S.env.obstacles=double(data);
    end

    function syncLimitsFromUI()
        S.env.xBounds=[H.xMin.Value H.xMax.Value];
        S.env.yBounds=[H.yMin.Value H.yMax.Value];
        S.env.robotRadius=H.robotRadius.Value;
        S.env.safetyMargin=H.safetyMargin.Value;
        S.params.vMax=H.vMax.Value;
        S.params.omegaMax=H.omegaMax.Value;
        S.params.aMax=H.aMax.Value;
        S.params.alphaMax=H.alphaMax.Value;
        S.params.aLatMax=H.aLatMax.Value;
        S.params.sampleTime=H.sampleTime.Value;
        S.params.settleTime=H.settleTime.Value;
        S.params.targetUtilization=H.targetUtilization.Value;
    end

    function syncWeightsFromUI()
        S.weights.lengthWeight=H.lengthWeight.Value;
        S.weights.obstacleWeight=H.obstacleWeight.Value;
        S.weights.clearanceTarget=H.clearanceTarget.Value;
        S.weights.curvatureWeight=H.curvatureWeight.Value;
        S.weights.curvatureReference=H.curvatureReference.Value;
        S.weights.smoothnessWeight=H.smoothnessWeight.Value;
        S.weights.curvatureJumpReference=H.curvatureJumpReference.Value;
        S.weights.penalizeInitialCurvature=H.PenalizeInitial.Value;
        S.weights.penalizeTerminalCurvature=H.PenalizeTerminal.Value;
        S.env.rotationPenalty=H.rotationPenalty.Value;
        S.env.reversePenalty=H.reversePenalty.Value;
    end

    function syncAllFromUI()
        syncScenarioFromUI();
        syncWeightsFromUI();
        % Controller values are updated live by slider callbacks.
    end

    function validateMapBounds()
        if any(~isfinite([S.env.xBounds S.env.yBounds])) || ...
                S.env.xBounds(1)>=S.env.xBounds(2) || S.env.yBounds(1)>=S.env.yBounds(2)
            error('Map bounds must have minimum < maximum.');
        end
        h=S.gridResolution;
        if any(abs(diff(S.env.xBounds)/h-round(diff(S.env.xBounds)/h))>1e-8) || ...
           any(abs(diff(S.env.yBounds)/h-round(diff(S.env.yBounds)/h))>1e-8)
            error('Map width and height must be integer multiples of the fixed %.3f m grid.',h);
        end
        if S.env.startState(1)<S.env.xBounds(1) || S.env.startState(1)>S.env.xBounds(2) || ...
           S.env.goalState(1)<S.env.xBounds(1) || S.env.goalState(1)>S.env.xBounds(2) || ...
           S.env.startState(2)<S.env.yBounds(1) || S.env.startState(2)>S.env.yBounds(2) || ...
           S.env.goalState(2)<S.env.yBounds(1) || S.env.goalState(2)>S.env.yBounds(2)
            error('Start and goal must lie inside the map bounds.');
        end
    end

    function ensureLibrary(force)
        if nargin<1, force=false; end
        if force || isempty(S.primitives)
            if ~isfile(S.baseMatPath)
                error('Bundled starter library is missing: %s',S.baseMatPath);
            end
            [S.primitives,S.cfg]=generate_c2_unicycle_motion_primitives( ...
                S.baseMatPath,S.outputDir,false);
        end
    end

    function updateSelectedObstacleControls()
        if S.selectedObstacle>=1 && S.selectedObstacle<=size(S.env.obstacles,1)
            r=S.env.obstacles(S.selectedObstacle,3);
            H.ObstacleRadiusSlider.Value=min(max(r,0.05),3.00);
            H.ObstacleRadiusEdit.Value=min(max(r,0.05),3.00);
            H.SelectedObstacleLabel.Text=sprintf('Selected: O%d | radius %.3f m',S.selectedObstacle,r);
        else
            H.SelectedObstacleLabel.Text='No obstacle selected';
            H.ObstacleRadiusSlider.Value=0.35;
            H.ObstacleRadiusEdit.Value=0.35;
        end
    end

    function clearComputed()
        S.lattice=[]; S.pathResult=[]; S.selected=[];
        S.trajectory=[]; S.tracking=[]; S.retimingReport=[];
        if isfield(H,'RunSimulationButton') && isvalid(H.RunSimulationButton)
            H.RunSimulationButton.Enable='off';
        end
        deleteIfGraphics(S.pathLine); S.pathLine=[];
        deleteIfGraphics(S.referenceLine); S.referenceLine=[];
        deleteIfGraphics(S.actualLine); S.actualLine=[];
    end

    function refreshMap()
        ax=H.Axes;
        cla(ax); hold(ax,'on');
        xlim(ax,S.env.xBounds); ylim(ax,S.env.yBounds);
        axis(ax,'equal'); grid(ax,'on'); box(ax,'on');
        ax.XGrid='on'; ax.YGrid='on';
        ang=linspace(0,2*pi,100);
        S.obstacleHandles=cell(size(S.env.obstacles,1),1);
        for ii=1:size(S.env.obstacles,1)
            c=S.env.obstacles(ii,1:2); r=S.env.obstacles(ii,3);
            [xx,yy]=circleXY(c,r);
            hp=patch('Parent',ax,'XData',xx,'YData',yy, ...
                'FaceColor',[0.85 0.22 0.20],'FaceAlpha',0.22, ...
                'EdgeColor',[0.72 0.12 0.12],'LineWidth',1.4);
            hp.ButtonDownFcn=@(src,event)onObstacleMouseDown(ii,src,event);
            hp.HitTest='on';
            S.obstacleHandles{ii}=hp;
            inflated=r+S.env.robotRadius+S.env.safetyMargin;
            plot(ax,c(1)+inflated*cos(ang),c(2)+inflated*sin(ang), ...
                'r--','LineWidth',0.9,'HitTest','off');
            plot(ax,c(1),c(2),'rx','LineWidth',1.1,'HitTest','off');
        end

        if ~isempty(S.pathResult) && isstruct(S.pathResult) && S.pathResult.success
            [px,py]=assembleGeometricPath(S.selected,S.pathResult.pathStates);
            S.pathLine=plot(ax,px,py,'Color',[0.08 0.35 0.78], ...
                'LineWidth',2.0,'HitTest','off');
        end
        if ~isempty(S.trajectory)
            S.referenceLine=plot(ax,S.trajectory.x,S.trajectory.y,'k:', ...
                'LineWidth',1.6,'HitTest','off');
        end
        if ~isempty(S.tracking)
            S.actualLine=plot(ax,S.tracking.x,S.tracking.y,'Color',[0.0 0.58 0.35], ...
                'LineWidth',1.7,'HitTest','off');
        end

        S.startMarker=plot(ax,S.env.startState(1),S.env.startState(2),'o', ...
            'MarkerSize',12,'MarkerFaceColor',[0.15 0.72 0.28], ...
            'MarkerEdgeColor',[0.05 0.35 0.12],'LineWidth',1.5, ...
            'ButtonDownFcn',@onStartMouseDown);
        S.startMarker.HitTest='on';
        S.goalMarker=plot(ax,S.env.goalState(1),S.env.goalState(2),'d', ...
            'MarkerSize',12,'MarkerFaceColor',[1.0 0.62 0.12], ...
            'MarkerEdgeColor',[0.58 0.31 0.02],'LineWidth',1.5, ...
            'ButtonDownFcn',@onGoalMouseDown);
        S.goalMarker.HitTest='on';
        updatePoseArrows();

        ax.TickLabelInterpreter = 'latex';
        title(ax,'Differential-drive robot workspace','Interpreter','latex');
        xlabel(ax,'$x$ (m)','Interpreter','latex');
        ylabel(ax,'$y$ (m)','Interpreter','latex');
        xlim(ax,S.env.xBounds); ylim(ax,S.env.yBounds);
        ax.ButtonDownFcn=@onAxesClick;
        ax.HitTest='on';
        ax.PickableParts='all';
        hold(ax,'off');
        drawnow limitrate;
    end

    function refreshObstacleStyles()
        for ii=1:numel(S.obstacleHandles)
            if isgraphics(S.obstacleHandles{ii})
                if ii==S.selectedObstacle
                    S.obstacleHandles{ii}.LineWidth=2.8;
                    S.obstacleHandles{ii}.FaceAlpha=0.34;
                else
                    S.obstacleHandles{ii}.LineWidth=1.4;
                    S.obstacleHandles{ii}.FaceAlpha=0.22;
                end
            end
        end
    end

    function updatePoseArrows()
        deleteIfGraphics(S.startArrow); deleteIfGraphics(S.goalArrow);
        ls=0.45;
        S.startArrow=quiver(H.Axes,S.env.startState(1),S.env.startState(2), ...
            ls*cos(S.env.startState(3)),ls*sin(S.env.startState(3)),0, ...
            'Color',[0.05 0.48 0.15],'LineWidth',1.8,'MaxHeadSize',2,'HitTest','off');
        S.goalArrow=quiver(H.Axes,S.env.goalState(1),S.env.goalState(2), ...
            ls*cos(S.env.goalState(3)),ls*sin(S.env.goalState(3)),0, ...
            'Color',[0.70 0.37 0.02],'LineWidth',1.8,'MaxHeadSize',2,'HitTest','off');
    end

    function [xx,yy]=circleXY(c,r)
        a=linspace(0,2*pi,90);
        xx=c(1)+r*cos(a); yy=c(2)+r*sin(a);
    end

    function x=snapToGrid(x,origin,upper)
        x=origin+round((x-origin)/S.gridResolution)*S.gridResolution;
        x=min(max(x,origin),upper);
    end

    function th=snapHeading(th)
        d=S.headingResolution;
        th=mod(round(th/d)*d,2*pi);
    end

    function setStatus(msg)
        if isfield(H,'Status') && isvalid(H.Status)
            H.Status.Text=msg;
        end
    end

    function addLog(msg)
        if ~isfield(H,'Log') || ~isvalid(H.Log), return; end
        v=H.Log.Value;
        if ischar(v), v=cellstr(v); end
        if isstring(v), v=cellstr(v); end
        v{end+1}=char(msg);
        if numel(v)>120, v=v(end-119:end); end
        H.Log.Value=v;
        drawnow limitrate;
    end

    function showError(ME)
        setStatus(['Error: ' ME.message]);
        addLog(['ERROR: ' ME.message]);
        uialert(fig,ME.message,'Navigation workbench error','Icon','error');
    end

    function onClose(~,~)
        delete(fig);
    end
end

%% --------------------------- FILE HELPERS -----------------------------
function [x,y]=assembleGeometricPath(selected,pathStates)
    x=[]; y=[];
    for k=1:numel(selected)
        p=selected(k);
        xx=pathStates(k,1)+double(p.x(:));
        yy=pathStates(k,2)+double(p.y(:));
        if k>1, xx=xx(2:end); yy=yy(2:end); end
        x=[x;xx]; y=[y;yy]; %#ok<AGROW>
    end
end

function deleteIfGraphics(h)
    if ~isempty(h) && all(isgraphics(h))
        delete(h);
    end
end

function traj2=applyGlobalTimeScale(traj,scale)
    traj2=traj;
    t0=traj.t(1);
    traj2.t=t0+(traj.t-t0)*scale;
    traj2.v=traj.v/scale;
    traj2.omega=traj.omega/scale;
    if isfield(traj,'aTangential'), traj2.aTangential=traj.aTangential/scale^2; end
    if isfield(traj,'aLateral'), traj2.aLateral=traj.aLateral/scale^2; end
    if isfield(traj,'alpha'), traj2.alpha=traj.alpha/scale^2; end
    if isfield(traj,'totalTime'), traj2.totalTime=traj.totalTime*scale; end
    if isfield(traj,'translationTime'), traj2.translationTime=traj.translationTime*scale; end
    if isfield(traj,'rotationTime'), traj2.rotationTime=traj.rotationTime*scale; end
    traj2.globalTimeScale=scale;
end

function s=yesNo(tf)
    if tf, s='PASS'; else, s='RETRY'; end
end
