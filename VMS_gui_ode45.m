function VMS_gui_ode45(robot, mode)
% VMS_gui creates an interactive GUI for a vehicle-manipulator model
% using the Robotics System Toolbox.
%
% Input
%   robot - RigidBodyTree model of the vehicle-manipulator system.
%   mode  - '2d' for the planar GUI or '3d' for the spatial GUI.

    %-------------------------
    % 1) Initialize robot state and mode-dependent settings
    %-------------------------
    BASE_HEADING_INDEX = 1;
    BASE_X_INDEX = 5;
    BASE_Y_INDEX = 6;
    ARM_Q1_INDEX = 8;
    ARM_Q2_INDEX = 9;

    if nargin < 2
        mode = '2d';
    end

    config = homeConfiguration(robot);
    armConfig = config([ARM_Q1_INDEX ARM_Q2_INDEX]);
    q1_initial = wrapToPi(armConfig(1));
    q2_initial = wrapToPi(armConfig(2));
    pathHistory_q1 = q1_initial;
    pathHistory_q2 = q2_initial;
    com = centerOfMass(robot, config);
    traceVisibility = 'on';
    simulationVisibility = 'on';
    simulationEnable = 'on';
    basePathHistory = [config(BASE_X_INDEX), config(BASE_Y_INDEX)];
    comPathHistory = com;
    appendBaseHistory = @appendBaseHistoryFn;
    appendComHistory = @appendComHistoryFn;
    simulateAction = @simulateMotion;


    if any(strcmpi(mode, {'2d', 'planar'}))
        figureName = '2-Link Planar Vehicle-Manipulator-System (Robotics System Toolbox)';
        mainTitle = 'Planar Two-link VMS';
        mainView = [0 90];
        mainZLim = [-0.1 0.1];
    elseif any(strcmpi(mode, {'3d', 'spatial'}))
        figureName = '2-Link Spatial Vehicle-Manipulator-System (Robotics System Toolbox)';
        mainTitle = 'Spatial Two-link VMS';
        mainView = [1 0.25 0.25];
        mainZLim = [0 1.5];
    else
        error('VMS_gui:InvalidMode', 'Mode must be ''2d'' or ''3d''.');
    end

    %-------------------------
    % 2) Create the figure and axes
    %-------------------------
    f = figure('Name', figureName, ...
        'NumberTitle', 'off', ...
        'MenuBar', 'none', ...
        'ToolBar', 'none', ...
        'WindowState', 'maximized');

    ax = axes('Parent', f, ...
              'Units', 'normalized', ...
              'Position', [0.05 0.1 0.6 0.8]);
    hold(ax, 'on');
    grid(ax, 'on');
    axis(ax, 'equal');

    robotHandle = show(robot, config, Visuals='on', Collisions='off', Frames='on', Parent=ax, PreservePlot=false);
    hBaseTrace = plot3(ax, basePathHistory(:, 1), basePathHistory(:, 2), zeros(size(basePathHistory, 1), 1), ...
        'b-', 'LineWidth', 1.5, 'Visible', traceVisibility);
    hComTrace = plot3(ax, comPathHistory(:, 1), comPathHistory(:, 2), comPathHistory(:, 3), ...
        'g--', 'LineWidth', 1.5, 'Visible', traceVisibility);
    title(ax, mainTitle);
    view(ax, mainView);
    xlim(ax, [-1.5 1.5]);
    ylim(ax, [-1.5 1.5]);
    zlim(ax, mainZLim);
    patches = findobj(robotHandle, 'Type', 'Patch');
    set(patches, 'FaceAlpha', 0.7);

    %-------------------------
    % 3) Joint-space visualization
    %-------------------------
    axJointSpace = axes('Parent', f, ...
                        'Units', 'normalized', ...
                        'Position', [0.68 0.70 0.27 0.25]);
    hold(axJointSpace, 'on');
    grid(axJointSpace, 'on');
    title(axJointSpace, 'Joint Space (q1, q2)');
    xlabel(axJointSpace, 'q1 (rad)');
    ylabel(axJointSpace, 'q2 (rad)');
    xlim(axJointSpace, [-pi pi]);
    ylim(axJointSpace, [-pi pi]);

    hJointMarker = plot(axJointSpace, q1_initial, q2_initial, 'ro', ...
                        'MarkerSize', 10, 'MarkerFaceColor', 'r');
    hJointTrace = plot(axJointSpace, q1_initial, q2_initial, 'r--', 'LineWidth', 1.5);

    %-------------------------
    % 4) Create sliders and labels
    %-------------------------
    uicontrol('Parent', f, ...
        'Style', 'slider', ...
        'Min', -pi, 'Max', pi, 'Value', config(ARM_Q1_INDEX), ...
        'Units', 'normalized', ...
        'Position', [0.7 0.58 0.2 0.05], ...
        'Callback', @(src, evt) sliderCallback(src, evt, ARM_Q1_INDEX, true));

    uicontrol('Parent', f, ...
        'Style', 'slider', ...
        'Min', -pi, 'Max', pi, 'Value', config(ARM_Q2_INDEX), ...
        'Units', 'normalized', ...
        'Position', [0.7 0.49 0.2 0.05], ...
        'Callback', @(src, evt) sliderCallback(src, evt, ARM_Q2_INDEX, true));

    uicontrol('Parent', f, ...
        'Style', 'slider', ...
        'Min', -1, 'Max', 1, 'Value', config(BASE_X_INDEX), ...
        'Units', 'normalized', ...
        'Position', [0.7 0.40 0.2 0.05], ...
        'Callback', @(src, evt) sliderCallback(src, evt, BASE_X_INDEX, false));

    uicontrol('Parent', f, ...
        'Style', 'slider', ...
        'Min', -1, 'Max', 1, 'Value', config(BASE_Y_INDEX), ...
        'Units', 'normalized', ...
        'Position', [0.7 0.31 0.2 0.05], ...
        'Callback', @(src, evt) sliderCallback(src, evt, BASE_Y_INDEX, false));

    uicontrol('Parent', f, ...
        'Style', 'slider', ...
        'Min', -pi, 'Max', pi, 'Value', 0, ...
        'Units', 'normalized', ...
        'Position', [0.7 0.22 0.2 0.05], ...
        'Callback', @(src, evt) sliderCallback(src, evt, BASE_HEADING_INDEX, false));

    uicontrol('Parent', f, ...
        'Style', 'text', ...
        'Units', 'normalized', ...
        'Position', [0.7 0.63 0.2 0.03], ...
        'String', 'Joint 1 Angle', ...
        'HorizontalAlignment', 'center');

    uicontrol('Parent', f, ...
        'Style', 'text', ...
        'Units', 'normalized', ...
        'Position', [0.7 0.54 0.2 0.03], ...
        'String', 'Joint 2 Angle', ...
        'HorizontalAlignment', 'center');

    uicontrol('Parent', f, ...
        'Style', 'text', ...
        'Units', 'normalized', ...
        'Position', [0.7 0.45 0.2 0.03], ...
        'String', 'Base X Position', ...
        'HorizontalAlignment', 'center');

    uicontrol('Parent', f, ...
        'Style', 'text', ...
        'Units', 'normalized', ...
        'Position', [0.7 0.36 0.2 0.03], ...
        'String', 'Base Y Position', ...
        'HorizontalAlignment', 'center');

    uicontrol('Parent', f, ...
        'Style', 'text', ...
        'Units', 'normalized', ...
        'Position', [0.7 0.27 0.2 0.03], ...
        'String', 'Base Heading', ...
        'HorizontalAlignment', 'center');

    %-------------------------
    % 5) Add display options and simulation controls
    %-------------------------
    checkboxVisuals = uicontrol('Parent', f, ...
        'Style', 'checkbox', ...
        'Units', 'normalized', ...
        'Position', [0.7 0.13 0.2 0.05], ...
        'Value', 1, ...
        'String', 'Show Visuals', ...
        'Callback', @(src, evt) checkboxCallback(src, evt));

    checkboxFrames = uicontrol('Parent', f, ...
        'Style', 'checkbox', ...
        'Units', 'normalized', ...
        'Position', [0.7 0.08 0.2 0.05], ...
        'Value', 1, ...
        'String', 'Show Joint Frames', ...
        'Callback', @(src, evt) checkboxCallback(src, evt));

    uicontrol('Parent', f, ...
        'Style', 'text', ...
        'Units', 'normalized', ...
        'Position', [0.70 0.175 0.04 0.03], ...
        'String', 'qdot0:', ...
        'HorizontalAlignment', 'left', ...
        'Visible', simulationVisibility);

    txtQd = uicontrol('Parent', f, ...
        'Style', 'edit', ...
        'Units', 'normalized', ...
        'Position', [0.74 0.175 0.06 0.035], ...
        'String', '[0 0]', ...
        'Enable', simulationEnable, ...
        'Visible', simulationVisibility);

    uicontrol('Parent', f, ...
        'Style', 'text', ...
        'Units', 'normalized', ...
        'Position', [0.81 0.175 0.04 0.03], ...
        'String', 'tau_ext:', ...
        'HorizontalAlignment', 'left', ...
        'Visible', simulationVisibility);

    txtTau = uicontrol('Parent', f, ...
        'Style', 'edit', ...
        'Units', 'normalized', ...
        'Position', [0.85 0.175 0.05 0.035], ...
        'String', '[10 -10]', ...
        'Enable', simulationEnable, ...
        'Visible', simulationVisibility);

    uicontrol('Parent', f, ...
        'Style', 'text', ...
        'Units', 'normalized', ...
        'Position', [0.7 0.045 0.12 0.03], ...
        'String', 'Sim Time (s):', ...
        'HorizontalAlignment', 'left', ...
        'Visible', simulationVisibility);

    txtSimTime = uicontrol('Parent', f, ...
        'Style', 'edit', ...
        'Units', 'normalized', ...
        'Position', [0.82 0.045 0.08 0.035], ...
        'String', '2', ...
        'Enable', simulationEnable, ...
        'Visible', simulationVisibility);

    btnSimulate = uicontrol('Parent', f, ...
        'Style', 'pushbutton', ...
        'Units', 'normalized', ...
        'Position', [0.7 0.005 0.2 0.035], ...
        'String', 'Simulate', ...
        'Enable', simulationEnable, ...
        'Visible', simulationVisibility, ...
        'Callback', @(src, evt) simulateAction());

    %-------------------------
    % 6) Nested callback functions
    %-------------------------
    function replotRobot()
        visualsOn = checkboxVisuals.Value;
        framesOn = checkboxFrames.Value;

        visOption = ternary(visualsOn, 'on', 'off');
        framesOption = ternary(framesOn, 'on', 'off');

        robotHandle = show(robot, config, 'Parent', ax, ...
            'PreservePlot', false, ...
            'Frames', framesOption, ...
            'Visuals', visOption);
        patches = findobj(robotHandle, 'Type', 'Patch');
        set(patches, 'FaceAlpha', 0.7);

        set(hBaseTrace, 'XData', basePathHistory(:, 1), ...
            'YData', basePathHistory(:, 2), ...
            'ZData', zeros(size(basePathHistory, 1), 1));
        set(hComTrace, 'XData', comPathHistory(:, 1), ...
            'YData', comPathHistory(:, 2), ...
            'ZData', comPathHistory(:, 3));

        q1_wrapped = wrapToPi(armConfig(1));
        q2_wrapped = wrapToPi(armConfig(2));
        set(hJointMarker, 'Visible', 'on');
        set(hJointMarker, 'XData', q1_wrapped, 'YData', q2_wrapped);
        set(hJointTrace, 'Visible', 'on');

        q1_history_wrapped = wrapToPi(pathHistory_q1);
        q2_history_wrapped = wrapToPi(pathHistory_q2);
        set(hJointTrace, 'XData', q1_history_wrapped, 'YData', q2_history_wrapped);

        view(axJointSpace, [0 90]);
        axis(axJointSpace, 'normal');
        grid(axJointSpace, 'on');
        xlim(axJointSpace, [-pi pi]);
        ylim(axJointSpace, [-pi pi]);
        title(axJointSpace, 'Joint Space (q1, q2)');
        xlabel(axJointSpace, 'q1 (rad)');
        ylabel(axJointSpace, 'q2 (rad)');
        zlabel(axJointSpace, '');

        view(ax, mainView);
        xlim(ax, [-1.5 1.5]);
        ylim(ax, [-1.5 1.5]);
        zlim(ax, mainZLim);

        drawnow;
    end

    function sliderCallback(src, ~, configIndex, isArmJoint)
        val = src.Value;
        config(configIndex) = val;

        if isArmJoint
            armConfig = config([ARM_Q1_INDEX ARM_Q2_INDEX]);
            pathHistory_q1(end+1) = wrapToPi(armConfig(1)); %#ok<AGROW>
            pathHistory_q2(end+1) = wrapToPi(armConfig(2)); %#ok<AGROW>
        end

        basePathHistory = appendBaseHistory(basePathHistory, config, configIndex);

        if configIndex == BASE_HEADING_INDEX
            baseOrientation = eul2quat([val 0 0]);
            config(1:4) = baseOrientation;
        end

        com = centerOfMass(robot, config);
        comPathHistory = appendComHistory(comPathHistory, com);

        replotRobot();
    end

    function checkboxCallback(~, ~)
        replotRobot();
    end

    function simulateMotion()
        tFinal = str2double(txtSimTime.String);
        if isnan(tFinal) || tFinal <= 0
            errordlg('Please enter a valid positive number for simulation time.');
            return;
        end

        qd0 = str2num(txtQd.String); %#ok<ST2NM>
        if numel(qd0) ~= 2 || any(isnan(qd0))
            errordlg('Please enter the initial joint velocities as a 2-element array, e.g. [-10 0].');
            return;
        end
        qd0 = qd0(:)';

        tau_ext = str2num(txtTau.String); %#ok<ST2NM>
        if numel(tau_ext) ~= 2 || any(isnan(tau_ext))
            errordlg('Please enter the external joint torques as a 2-element array, e.g. [20 -10].');
            return;
        end
        tau_ext = tau_ext(:)';

        set(btnSimulate, 'Enable', 'off');
        cleanupButton = onCleanup(@() set(btnSimulate, 'Enable', simulationEnable)); %#ok<NASGU>

        dt = 0.01;
        tVec = 0:dt:tFinal;
        if numel(tVec) < 2
            tVec = [0, tFinal];
        end

        ext_forces = zeros(1, 8);
        ext_forces(7:8) = tau_ext;
        
        twist = zeros(1, 8);
        twist(7:8) = qd0;

        eul = quat2eul(config(1:4));
        h = [eul(1), config([BASE_X_INDEX BASE_Y_INDEX])];
        q = config([ARM_Q1_INDEX ARM_Q2_INDEX]);

        state0 = [h, q, twist(3:5), twist(7:8)]';

        
        [t, state] = ode45(@(t, state) robotODE(t, state, robot, ext_forces), tVec, state0);

        config_history = zeros(numel(tVec), 9);
        twist_history = zeros(numel(tVec), 8);
        comPathHistory = zeros(numel(tVec), 3);
        basePathHistory = zeros(numel(tVec), 2);
        pathHistory_q1 = zeros(1, numel(tVec));
        pathHistory_q2 = zeros(1, numel(tVec));

        for k = 1:numel(tVec)
            h = state(k, 1:3);
            q = state(k, 4:5);
            q = wrapToPi(q);
            v = state(k, 6:8);
            qd = state(k, 9:10);

            baseOrientation = eul2quat([h(1) 0 0]);
            basePosition = [h(2) h(3) 0];
            config = [baseOrientation, basePosition, q];
            armConfig = q;
            config_history(k, :) = config;

            twist_history(k, :) = [0, 0, v, 0, qd];

            pathHistory_q1(k) = wrapToPi(q(1));
            pathHistory_q2(k) = wrapToPi(q(2));
            basePathHistory(k, :) = [h(2), h(3)];
            comPathHistory(k, :) = centerOfMass(robot, config);
            
        end

        for k = 1:numel(tVec)
            config = config_history(k, :);
            armConfig = config([ARM_Q1_INDEX ARM_Q2_INDEX]);
            replotRobot();
        end

        historyFileName = sprintf('data/simulation_history_%s.mat', datestr(now, 'yyyymmdd_HHMMSS'));
        save(historyFileName)

    end


    function dstate = robotODE(t, state, robot, ext_forces)

        h = state(1:3);
        q = state(4:5);
        v = state(6:8);
        qd = state(9:10);

        quat_base = eul2quat([h(1) 0 0]);
        xi = [h(2) h(3) 0];
        config = [quat_base, xi, q'];

        twist = zeros(1, 8);
        twist(3:5) = v';
        twist(7:8) = qd';

        twist_dot = forwardDynamics(robot, config, twist, ext_forces);

        vd = twist_dot(3:5);
        qdd = twist_dot(7:8);

        hd = [1 0 0; 0 cos(h(1)) -sin(h(1)); 0 sin(h(1)) cos(h(1))] * v;
        
        % Pack derivatives: [rate of change of configuration; accelerations]
        dstate = [hd;qd;vd';qdd'];
    end


    function newBaseHistory = appendBaseHistoryFn(baseHistory, currentConfig, configIndex)
        newBaseHistory = baseHistory;
        if configIndex == BASE_X_INDEX || configIndex == BASE_Y_INDEX
            newBaseHistory(end+1, :) = currentConfig([BASE_X_INDEX BASE_Y_INDEX]); %#ok<AGROW>
        end
    end

    function newComHistory = appendComHistoryFn(comHistory, currentCom)
        newComHistory = comHistory;
        newComHistory(end+1, :) = currentCom; %#ok<AGROW>
    end
    
    function out = ternary(cond, valTrue, valFalse)
        if cond
            out = valTrue;
        else
            out = valFalse;
        end
    end

end